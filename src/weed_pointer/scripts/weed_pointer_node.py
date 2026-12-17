#!/usr/bin/env python3
"""FastAPI bridge between the smartphone GUI and a ROS 2 selection service."""

import asyncio
import socket
import sys
import threading
from pathlib import Path
from typing import List, Optional

import rclpy
import uvicorn
from ament_index_python.packages import get_package_share_directory
from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, StrictInt
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from weed_pointer.srv import SetDiceFaces, SetSelection


class SelectionPayload(BaseModel):
    opposite_court: bool
    selected_area_ids: List[int]
    selected_cell_ids: List[int]


class DiceFacesPayload(BaseModel):
    # None means that this side has not been selected yet.
    left_face: Optional[StrictInt] = None
    right_face: Optional[StrictInt] = None


class WeedPointerNode(Node):
    def __init__(self):
        super().__init__('weed_pointer')

        self.declare_parameter('web_bind_address', '0.0.0.0')
        self.declare_parameter('web_port', 8080)
        self.declare_parameter('advertise_ip', '')
        self.declare_parameter(
            'selection_service_name', '/weed_pointer/set_selection'
        )
        self.declare_parameter(
            'dice_service_name', '/weed_pointer/set_dice_faces'
        )
        self.declare_parameter('service_timeout_sec', 2.0)

        self.web_bind_address = str(
            self.get_parameter('web_bind_address').value
        )
        self.web_port = int(self.get_parameter('web_port').value)
        self.advertise_ip = str(self.get_parameter('advertise_ip').value).strip()
        self.selection_service_name = str(
            self.get_parameter('selection_service_name').value
        )
        self.dice_service_name = str(
            self.get_parameter('dice_service_name').value
        )
        self.service_timeout_sec = float(
            self.get_parameter('service_timeout_sec').value
        )

        if not 1 <= self.web_port <= 65535:
            raise ValueError('web_port must be between 1 and 65535')
        if self.service_timeout_sec <= 0.0:
            raise ValueError('service_timeout_sec must be greater than zero')

        self.selection_client = self.create_client(
            SetSelection, self.selection_service_name
        )
        self.dice_client = self.create_client(
            SetDiceFaces, self.dice_service_name
        )
        self._state_lock = threading.Lock()
        self._last_selection = {
            'opposite_court': False,
            'selected_area_ids': [],
            'selected_cell_ids': [],
        }
        # Keep partial and complete dice selections on the PC-side node so
        # refreshing the smartphone page restores them without resending.
        self._last_dice_faces = {
            'left_face': None,
            'right_face': None,
        }

    def get_dice_faces_snapshot(self):
        with self._state_lock:
            return dict(self._last_dice_faces)

    def save_dice_faces_snapshot(self, payload):
        with self._state_lock:
            self._last_dice_faces = {
                'left_face': payload.left_face,
                'right_face': payload.right_face,
            }

    def get_selection_snapshot(self):
        with self._state_lock:
            return {
                'opposite_court': self._last_selection['opposite_court'],
                'selected_area_ids': list(
                    self._last_selection['selected_area_ids']
                ),
                'selected_cell_ids': list(
                    self._last_selection['selected_cell_ids']
                ),
            }

    def save_selection_snapshot(self, payload):
        with self._state_lock:
            self._last_selection = {
                'opposite_court': bool(payload.opposite_court),
                'selected_area_ids': list(payload.selected_area_ids),
                'selected_cell_ids': list(payload.selected_cell_ids),
            }

    async def call_ros_service(self, client, request):
        """Await an rclpy service future without blocking FastAPI's event loop."""
        loop = asyncio.get_running_loop()
        result_future = loop.create_future()
        ros_future = client.call_async(request)

        def complete_from_ros(done_future):
            def resolve_result():
                if result_future.done():
                    return
                try:
                    result_future.set_result(done_future.result())
                except Exception as exc:
                    result_future.set_exception(exc)

            try:
                loop.call_soon_threadsafe(resolve_result)
            except RuntimeError:
                pass

        ros_future.add_done_callback(complete_from_ros)
        return await asyncio.wait_for(
            result_future, timeout=self.service_timeout_sec
        )

    async def call_selection_service(self, request):
        return await self.call_ros_service(self.selection_client, request)

    async def call_dice_faces_service(self, request):
        return await self.call_ros_service(self.dice_client, request)


def create_app(node: WeedPointerNode, web_directory: Path):
    app = FastAPI(
        title='Weed Pointer',
        docs_url=None,
        redoc_url=None,
        openapi_url=None,
    )
    request_lock = asyncio.Lock()

    @app.get('/')
    async def index():
        return FileResponse(web_directory / 'index.html')

    @app.get('/api/status')
    async def status():
        return {
            'ros_service_available': node.selection_client.service_is_ready(),
            'service_name': node.selection_service_name,
            'dice_service_available': node.dice_client.service_is_ready(),
            'dice_service_name': node.dice_service_name,
            'web_port': node.web_port,
        }

    @app.get('/api/selection')
    async def get_selection():
        return node.get_selection_snapshot()

    @app.post('/api/selection')
    async def set_selection(payload: SelectionPayload):
        area_ids = payload.selected_area_ids
        cell_ids = payload.selected_cell_ids

        if len(area_ids) != len(cell_ids):
            raise HTTPException(
                status_code=422,
                detail='selected_area_ids and selected_cell_ids must have equal lengths.',
            )
        if len(area_ids) > 3:
            raise HTTPException(
                status_code=422,
                detail='At most 3 cells can be selected.',
            )

        pairs = list(zip(area_ids, cell_ids))
        if any(area_id < 1 or area_id > 12 for area_id, _ in pairs):
            raise HTTPException(
                status_code=422, detail='Area IDs must be between 1 and 12.'
            )
        if any(cell_id < 0 or cell_id > 14 for _, cell_id in pairs):
            raise HTTPException(
                status_code=422, detail='Cell IDs must be between 0 and 14.'
            )
        if len(set(pairs)) != len(pairs):
            raise HTTPException(
                status_code=422, detail='Duplicate area/cell pairs are not allowed.'
            )

        async with request_lock:
            if not node.selection_client.service_is_ready():
                raise HTTPException(
                    status_code=503,
                    detail=(
                        'ROS 2 selection service is not available: '
                        + node.selection_service_name
                    ),
                )

            request = SetSelection.Request()
            request.opposite_court = bool(payload.opposite_court)
            request.selected_area_ids = [int(value) for value in area_ids]
            request.selected_cell_ids = [int(value) for value in cell_ids]

            try:
                response = await node.call_selection_service(request)
            except asyncio.TimeoutError:
                raise HTTPException(
                    status_code=504,
                    detail='Timed out while waiting for the ROS 2 service response.',
                )
            except Exception as exc:
                node.get_logger().error(
                    'ROS 2 selection service call failed: %s' % exc
                )
                raise HTTPException(
                    status_code=502,
                    detail='ROS 2 service call failed: ' + str(exc),
                )

            if not response.success:
                message = response.message or 'The ROS 2 service rejected the selection.'
                raise HTTPException(status_code=409, detail=message)

            node.save_selection_snapshot(payload)
            return {
                'success': True,
                'message': response.message or 'Selection sent to ROS 2.',
                'selected_count': len(area_ids),
            }

    @app.get('/api/dice_faces')
    async def get_dice_faces():
        return node.get_dice_faces_snapshot()

    @app.post('/api/dice_faces')
    async def set_dice_faces(payload: DiceFacesPayload):
        for side_name, face in (
            ('left_face', payload.left_face),
            ('right_face', payload.right_face),
        ):
            if face is not None and (
                isinstance(face, bool) or not 1 <= face <= 6
            ):
                raise HTTPException(
                    status_code=422,
                    detail=side_name + ' must be null or an integer from 1 to 6.',
                )

        async with request_lock:
            # Save even a partial selection on the PC. Refreshing the page
            # restores it, but a ROS command is sent only for a complete pair.
            node.save_dice_faces_snapshot(payload)

            if payload.left_face is None or payload.right_face is None:
                return {
                    'success': True,
                    'sent': False,
                    'message': 'Dice selection saved; select both sides to send.',
                }

            if not node.dice_client.service_is_ready():
                raise HTTPException(
                    status_code=503,
                    detail=(
                        'ROS 2 dice service is not available: '
                        + node.dice_service_name
                    ),
                )

            request = SetDiceFaces.Request()
            request.left_face = int(payload.left_face)
            request.right_face = int(payload.right_face)

            try:
                response = await node.call_dice_faces_service(request)
            except asyncio.TimeoutError:
                raise HTTPException(
                    status_code=504,
                    detail='Timed out while waiting for the ROS 2 dice service response.',
                )
            except Exception as exc:
                node.get_logger().error(
                    'ROS 2 dice service call failed: %s' % exc
                )
                raise HTTPException(
                    status_code=502,
                    detail='ROS 2 dice service call failed: ' + str(exc),
                )

            if not response.success:
                message = response.message or 'The ROS 2 dice service rejected the faces.'
                raise HTTPException(status_code=409, detail=message)

            return {
                'success': True,
                'sent': True,
                'message': response.message or 'Dice faces sent to ROS 2.',
                'left_face': payload.left_face,
                'right_face': payload.right_face,
            }

    app.mount(
        '/assets',
        StaticFiles(directory=str(web_directory)),
        name='assets',
    )

    qr_path = Path.home() / '.ros' / 'weed_pointer' / 'qr.svg'

    @app.get('/qr.svg')
    async def qr_code():
        if not qr_path.is_file():
            raise HTTPException(status_code=404, detail='QR code has not been generated.')
        return FileResponse(qr_path, media_type='image/svg+xml')

    return app


def detect_lan_ip():
    """Find the source address selected by the default route without sending data."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.connect(('192.0.2.1', 80))
        address = sock.getsockname()[0]
        if address and not address.startswith('127.'):
            return address
    except OSError:
        pass
    finally:
        sock.close()

    try:
        candidates = socket.getaddrinfo(
            socket.gethostname(), None, family=socket.AF_INET
        )
        for candidate in candidates:
            address = candidate[4][0]
            if not address.startswith('127.'):
                return address
    except OSError:
        pass
    return '127.0.0.1'


def generate_qr(url: str):
    output_path = Path.home() / '.ros' / 'weed_pointer' / 'qr.svg'
    output_path.parent.mkdir(parents=True, exist_ok=True)

    try:
        import qrcode
        from qrcode.image.svg import SvgPathImage

        qr = qrcode.QRCode(
            version=None,
            error_correction=qrcode.constants.ERROR_CORRECT_M,
            box_size=6,
            border=3,
        )
        qr.add_data(url)
        qr.make(fit=True)
        image = qr.make_image(image_factory=SvgPathImage)
        image.save(str(output_path))

        print('\nScan this QR code to open Weed Pointer:')
        qr.print_ascii(out=sys.stdout, invert=True)
        print('QR SVG: ' + str(output_path))
        return output_path
    except Exception as exc:
        print(
            'WARNING: QR code generation failed: %s' % exc,
            file=sys.stderr,
        )
        print('Open this URL manually: ' + url, file=sys.stderr)
        return None


def main(args=None):
    rclpy.init(args=args)
    node = WeedPointerNode()

    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    ros_thread = threading.Thread(target=executor.spin, daemon=True)
    ros_thread.start()

    advertised_ip = node.advertise_ip or detect_lan_ip()
    url = 'http://%s:%d' % (advertised_ip, node.web_port)
    generate_qr(url)

    print('\n' + '=' * 58)
    print(' Weed Pointer Web GUI')
    print('=' * 58)
    print('URL: ' + url)
    print('ROS 2 service: ' + node.selection_service_name)
    print(
        'Service available: %s'
        % ('YES' if node.selection_client.service_is_ready() else 'NO (waiting)')
    )
    print('=' * 58 + '\n')

    web_directory = (
        Path(get_package_share_directory('weed_pointer')) / 'web'
    )
    app = create_app(node, web_directory)

    try:
        uvicorn.run(
            app,
            host=node.web_bind_address,
            port=node.web_port,
            log_level='info',
        )
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        ros_thread.join(timeout=2.0)


if __name__ == '__main__':
    main()
