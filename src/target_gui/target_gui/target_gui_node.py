import math
import queue
import threading
import time
import tkinter as tk

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from shoot_belt.srv import (
    DistanceModelCorrection, ManualCurrent, TargetDistance)

from std_msgs.msg import Empty, Float32, Float64, UInt8

from std_srvs.srv import Trigger


class TargetGui(Node):
    """Touch GUI for configuring the current used by the next shot."""

    def __init__(self):
        super().__init__('target_gui')

        self.declare_parameter('service_name', '/shoot_belt/manual_current')
        self.declare_parameter('stop_topic', '/shoot_belt/stop')
        self.declare_parameter(
            'reset_origin_service_name', '/shoot_belt/reset_origin')
        self.declare_parameter(
            'state_topic', '/shoot_belt/manual_current_state')
        self.declare_parameter(
            'current_offset_topic', '/shoot_belt/manual_current_offset')
        self.declare_parameter(
            'target_distance_service_name', '/shoot_belt/target_distance')
        self.declare_parameter(
            'target_distance_state_topic', '/shoot_belt/target_distance_state')
        self.declare_parameter(
            'distance_model_correction_service_name',
            '/shoot_belt/distance_model_correction')
        self.declare_parameter(
            'distance_model_correction_state_topic',
            '/shoot_belt/distance_model_correction_state')
        self.declare_parameter(
            'operation_state_topic', '/shoot_belt/operation_state')
        self.declare_parameter('operation_state_timeout_sec', 1.0)
        self.declare_parameter('full_screen', True)

        self.service_name = str(self.get_parameter('service_name').value)
        self.stop_topic = str(self.get_parameter('stop_topic').value)
        self.reset_origin_service_name = str(
            self.get_parameter('reset_origin_service_name').value)
        self.state_topic = str(self.get_parameter('state_topic').value)
        self.current_offset_topic = str(
            self.get_parameter('current_offset_topic').value)
        self.target_distance_service_name = str(
            self.get_parameter('target_distance_service_name').value)
        self.target_distance_state_topic = str(
            self.get_parameter('target_distance_state_topic').value)
        self.distance_model_correction_service_name = str(
            self.get_parameter('distance_model_correction_service_name').value)
        self.distance_model_correction_state_topic = str(
            self.get_parameter('distance_model_correction_state_topic').value)
        self.operation_state_topic = str(
            self.get_parameter('operation_state_topic').value)
        self.operation_state_timeout_sec = float(
            self.get_parameter('operation_state_timeout_sec').value)
        if (not math.isfinite(self.operation_state_timeout_sec) or
                self.operation_state_timeout_sec <= 0.0):
            raise ValueError('operation_state_timeout_sec must be finite and > 0')
        self.last_operation_state_time = None
        self.operation_state_stale = True
        self.full_screen = bool(self.get_parameter('full_screen').value)

        self.event_queue = queue.Queue()
        self.request_in_flight = False
        self.reset_request_in_flight = False
        self.resetting_state_seen = False
        self.reset_request_id = 0
        self.reset_status_after_id = None
        self.operation_request_timeout_after_id = None
        self.target_distance_request_in_flight = False
        self.target_distance_request_timeout_after_id = None
        self.distance_model_correction_request_in_flight = False
        self.distance_model_correction_timeout_after_id = None
        self.operation_state = None

        self.client = self.create_client(ManualCurrent, self.service_name)
        self.target_distance_client = self.create_client(
            TargetDistance, self.target_distance_service_name)
        self.distance_model_correction_client = self.create_client(
            DistanceModelCorrection, self.distance_model_correction_service_name)
        self.stop_publisher = self.create_publisher(Empty, self.stop_topic, 10)
        self.reset_origin_client = self.create_client(
            Trigger, self.reset_origin_service_name)
        state_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.state_sub = self.create_subscription(
            Float32, self.state_topic, self._on_current_state, state_qos)
        self.current_offset_sub = self.create_subscription(
            Float32, self.current_offset_topic,
            self._on_current_offset, state_qos)
        self.operation_state_sub = self.create_subscription(
            UInt8, self.operation_state_topic, self._on_operation_state, state_qos)
        self.target_distance_state_sub = self.create_subscription(
            Float64, self.target_distance_state_topic,
            self._on_target_distance_state, state_qos)
        self.distance_model_correction_state_sub = self.create_subscription(
            Float64, self.distance_model_correction_state_topic,
            self._on_distance_model_correction_state, state_qos)

        self.root = tk.Tk()
        self.root.title('Target GUI - 射出電流設定')
        self.root.configure(bg='#202124')
        self.root.geometry('1280x800')
        self.root.minsize(800, 480)
        self.root.protocol('WM_DELETE_WINDOW', self.close_window)
        self.root.bind('<Escape>', lambda _event: self.close_window())
        self.root.bind('<F11>', lambda _event: self.toggle_full_screen())

        # Split the screen into left and right halves. The fixed buttons
        # span the full height of the left half.
        self.root.grid_rowconfigure(
            0, weight=8, uniform='vertical_split')
        self.root.grid_rowconfigure(
            1, weight=2, uniform='vertical_split')
        self.root.grid_columnconfigure(0, weight=1, uniform='screen')
        self.root.grid_columnconfigure(1, weight=1, uniform='screen')

        self.fixed_frame = tk.Frame(self.root, bg='#202124')
        self.fixed_frame.grid(
            row=0, column=0, sticky='nsew',
            padx=(10, 5), pady=(10, 0))
        for row in range(4):
            self.fixed_frame.grid_rowconfigure(
                row, weight=1, uniform='fixed_bucket')
        self.fixed_frame.grid_columnconfigure(0, weight=1)
        self.fixed_buttons = []
        fixed_bucket_options = (
            ('高', ManualCurrent.Request.SET_FIXED_BUCKET_1),
            ('中', ManualCurrent.Request.SET_FIXED_BUCKET_2),
            ('低', ManualCurrent.Request.SET_FIXED_BUCKET_3),
            ('移動', ManualCurrent.Request.SET_MOVE),
        )
        for row, (label, operation) in enumerate(fixed_bucket_options):
            button = tk.Button(
                self.fixed_frame,
                text=label,
                command=lambda op=operation: self._send_operation(op),
                font=('Sans', 24, 'bold'),
                bg='#3569a8', fg='white',
                activebackground='#467fc4', activeforeground='white',
                relief=tk.FLAT, bd=0, takefocus=False,
            )
            button.grid(
                row=row, column=0, sticky='nsew',
                pady=(0, 5) if row < 3 else (0, 0))
            self.fixed_buttons.append(button)

        # Use the former lower-left control area for the two distance-model
        # correction buttons. Both requests are handled by shoot_belt's service.
        self.correction_frame = tk.Frame(self.root, bg='#202124')
        self.correction_frame.grid(
            row=1, column=0, sticky='nsew', padx=(10, 5), pady=(5, 10))
        self.correction_frame.grid_rowconfigure(0, weight=1)
        self.correction_frame.grid_columnconfigure(0, weight=1, uniform='correction')
        self.correction_frame.grid_columnconfigure(1, weight=1, uniform='correction')

        self.distance_correction_up_button = tk.Button(
            self.correction_frame,
            text='補正-m',
            command=lambda: self._send_distance_model_correction(
                DistanceModelCorrection.Request.INCREASE),
            font=('Sans', 22, 'bold'),
            bg='#a64d4d', fg='white',
            activebackground='#c76363', activeforeground='white',
            disabledforeground='#9aa0a6',
            relief=tk.FLAT, bd=0, takefocus=False, state=tk.DISABLED,
        )
        self.distance_correction_up_button.grid(
            row=0, column=0, sticky='nsew', padx=(0, 3))

        self.distance_correction_down_button = tk.Button(
            self.correction_frame,
            text='補正+m',
            command=lambda: self._send_distance_model_correction(
                DistanceModelCorrection.Request.DECREASE),
            font=('Sans', 22, 'bold'),
            bg='#36865a', fg='white',
            activebackground='#49a873', activeforeground='white',
            disabledforeground='#9aa0a6',
            relief=tk.FLAT, bd=0, takefocus=False, state=tk.DISABLED,
        )
        self.distance_correction_down_button.grid(
            row=0, column=1, sticky='nsew', padx=(3, 0))

        self.main_frame = tk.Frame(self.root, bg='#202124')
        self.main_frame.grid(
            row=0, column=1, sticky='nsew', padx=(5, 10), pady=(10, 0))
        # Keep the CANCEL/RESET height ratio at 3:1.
        self.main_frame.grid_rowconfigure(0, weight=3, uniform='control_area')
        self.main_frame.grid_rowconfigure(1, weight=1, uniform='control_area')
        self.main_frame.grid_columnconfigure(0, weight=5, uniform='main')
        self.main_frame.grid_columnconfigure(1, weight=10, uniform='main')

        # CANCEL occupies the upper 3/4 of the shared control area.
        # RESET occupies the lower 1/4; this is the same 3:1 ratio as before.
        self.brake_button = tk.Button(
            self.main_frame,
            text='CANCEL',
            command=self._send_brake,
            font=('Sans', 26, 'bold'),
            bg='#5f6368', fg='white',
            activebackground='#777b80', activeforeground='white',
            relief=tk.FLAT, bd=0, takefocus=False,
        )
        self.brake_button.grid(
            row=0, column=0, sticky='nsew', padx=6, pady=(0, 5))

        # Draw one persistent outer frame around both the RESET button and
        # its lower result-display area. The highlight border reserves its own
        # space, so the child widgets cannot cover the bottom edge.
        self.reset_container = tk.Frame(
            self.main_frame,
            bg='#5f6368',
            bd=0,
            relief=tk.FLAT,
            highlightthickness=2,
            highlightbackground='#9aa0a6',
            highlightcolor='#9aa0a6',
        )
        self.reset_container.grid(
            row=1, column=0, sticky='nsew', padx=6, pady=(0, 0))

        self.reset_button = tk.Button(
            self.reset_container,
            text='RESET',
            command=self._send_reset_origin,
            font=('Sans', 26, 'bold'),
            bg='#5f6368', fg='white',
            activebackground='#777b80', activeforeground='white',
            relief=tk.FLAT, bd=0, highlightthickness=0, takefocus=False,
        )
        # Keep the button inside the outer frame's 2 px border. Disabling its
        # own focus highlight prevents a second line along the upper edge.
        self.reset_button.place(
            x=2, y=2,
            relwidth=1.0, width=-4,
            relheight=1.0, height=-4)

        # This label overlays only the lower edge of the button. The RESET
        # button text itself never changes or moves while showing the result.
        self.reset_result_label = tk.Label(
            self.reset_container,
            text='',
            font=('Sans', 11, 'bold'),
            fg='#d9dce0', bg='#5f6368',
            anchor='center',
            takefocus=False,
        )
        self.reset_result_label.place(
            relx=0.5, rely=1.0, y=-2, anchor='s',
            relwidth=1.0, width=-4, height=22)
        self.reset_result_label.bind(
            '<Button-1>', lambda _event: self._send_reset_origin())
        self.reset_button.configure(state=tk.DISABLED)

        self.right_frame = tk.Frame(self.main_frame, bg='#202124')
        # Span both control rows: UP starts with CANCEL, and DOWN ends
        # with the bottom edge of the RESET outer frame.
        self.right_frame.grid(
            row=0, column=1, rowspan=2, sticky='nsew', padx=(6, 0), pady=0)
        self.right_frame.grid_rowconfigure(0, weight=1, uniform='right')
        self.right_frame.grid_rowconfigure(1, weight=1, uniform='right')
        self.right_frame.grid_columnconfigure(0, weight=1, uniform='right_columns')
        self.right_frame.grid_columnconfigure(1, weight=1, uniform='right_columns')

        self.up_button = tk.Button(
            self.right_frame,
            text='UP[A]',
            command=lambda: self._send_operation(
                ManualCurrent.Request.INCREASE),
            font=('Sans', 23, 'bold'),
            bg='#36865a', fg='white',
            activebackground='#49a873', activeforeground='white',
            relief=tk.FLAT, bd=0, takefocus=False,
        )
        self.up_button.grid(
            row=0, column=0, sticky='nsew', padx=(0, 3), pady=(0, 5))

        self.distance_up_button = tk.Button(
            self.right_frame,
            text='UP[m]',
            command=lambda: self._send_target_distance(
                TargetDistance.Request.INCREASE),
            font=('Sans', 23, 'bold'),
            bg='#36865a', fg='white',
            activebackground='#49a873', activeforeground='white',
            relief=tk.FLAT, bd=0, takefocus=False,
        )
        self.distance_up_button.grid(
            row=0, column=1, sticky='nsew', padx=(3, 0), pady=(0, 5))

        self.down_button = tk.Button(
            self.right_frame,
            text='DOWN[A]',
            command=lambda: self._send_operation(
                ManualCurrent.Request.DECREASE),
            font=('Sans', 23, 'bold'),
            bg='#a64d4d', fg='white',
            activebackground='#c76363', activeforeground='white',
            relief=tk.FLAT, bd=0, takefocus=False,
        )
        self.down_button.grid(
            row=1, column=0, sticky='nsew', padx=(0, 3), pady=(0, 0))

        self.distance_down_button = tk.Button(
            self.right_frame,
            text='DOWN[m]',
            command=lambda: self._send_target_distance(
                TargetDistance.Request.DECREASE),
            font=('Sans', 23, 'bold'),
            bg='#a64d4d', fg='white',
            activebackground='#c76363', activeforeground='white',
            relief=tk.FLAT, bd=0, takefocus=False,
        )
        self.distance_down_button.grid(
            row=1, column=1, sticky='nsew', padx=(3, 0), pady=(0, 0))

        # Current, operation-state, and target-distance indicators share
        # the lower row in three compact columns.
        self.footer = tk.Frame(self.root, bg='#303134')
        self.footer.grid(
            row=1, column=1, sticky='nsew', padx=(5, 10), pady=(5, 10))
        self.footer.grid_rowconfigure(0, weight=1)
        for column in range(3):
            self.footer.grid_columnconfigure(column, weight=1, uniform='footer')

        self.current_display_frame = tk.Frame(
            self.footer, bg='#303134')
        self.current_display_frame.grid(
            row=0, column=0, sticky='nsew', padx=(8, 4), pady=4)
        self.current_display_frame.grid_rowconfigure(0, weight=4)
        self.current_display_frame.grid_rowconfigure(1, weight=2)
        self.current_display_frame.grid_rowconfigure(2, weight=1)
        self.current_display_frame.grid_columnconfigure(0, weight=1)

        self.current_var = tk.StringVar(value='--.-- A')
        self.current_label = tk.Label(
            self.current_display_frame,
            textvariable=self.current_var,
            font=('Sans', 34, 'bold'),
            fg='white', bg='#303134',
            anchor='center',
        )
        self.current_label.grid(
            row=0, column=0, sticky='nsew', pady=(4, 0))

        self.current_offset_var = tk.StringVar(value='--.- A')
        self.current_offset_label = tk.Label(
            self.current_display_frame,
            textvariable=self.current_offset_var,
            font=('Sans', 20, 'bold'),
            fg='#c7c9cc', bg='#303134',
            anchor='center',
        )
        self.current_offset_label.grid(
            row=1, column=0, sticky='nsew', pady=(0, 0))

        self.distance_model_correction_var = tk.StringVar(
            value='--.-m')
        self.distance_model_correction_label = tk.Label(
            self.current_display_frame,
            textvariable=self.distance_model_correction_var,
            font=('Sans', 14, 'bold'),
            fg='#9aa0a6', bg='#303134',
            anchor='center',
        )
        self.distance_model_correction_label.grid(
            row=2, column=0, sticky='nsew', pady=(0, 3))

        self.operation_state_var = tk.StringVar(value='NO LINK')
        self.operation_state_label = tk.Label(
            self.footer,
            textvariable=self.operation_state_var,
            font=('Sans', 24, 'bold'),
            fg='#9aa0a6', bg='#303134',
            anchor='center',
        )
        self.operation_state_label.grid(
            row=0, column=1, sticky='nsew', padx=4, pady=8)

        self.target_distance_var = tk.StringVar(value='--.-- m')
        self.target_distance_label = tk.Label(
            self.footer,
            textvariable=self.target_distance_var,
            font=('Sans', 34, 'bold'),
            fg='white', bg='#303134',
            anchor='center',
        )
        self.target_distance_label.grid(
            row=0, column=2, sticky='nsew', padx=(4, 8), pady=8)

        self.root.update_idletasks()
        if self.full_screen:
            self.root.attributes('-fullscreen', True)

        self.root.after(50, self._process_ros_events)
        self.get_logger().info(
            f'Target GUI ready: current_service={self.service_name}, '
            f'stop_topic={self.stop_topic}, '
            f'reset_origin_service={self.reset_origin_service_name}, '
            f'state_topic={self.state_topic}, '
            f'current_offset_topic={self.current_offset_topic}, '
            f'operation_state_topic={self.operation_state_topic}, '
            f'operation_state_timeout={self.operation_state_timeout_sec:.2f}s, '
            f'distance_correction_service={self.distance_model_correction_service_name}')

    def _on_current_state(self, message):
        if math.isfinite(message.data):
            self.event_queue.put(('current_state', float(message.data)))

    def _on_current_offset(self, message):
        if math.isfinite(message.data):
            self.event_queue.put(('current_offset', float(message.data)))

    def _on_target_distance_state(self, message):
        if math.isfinite(message.data):
            self.event_queue.put(('target_distance_state', float(message.data)))

    @staticmethod
    def _format_distance_model_correction(correction_m):
        # The model applies the correction with the opposite sign to the
        # operator-facing indication. Normalize rounded negative zero as +0.00.
        display_value = f'{-correction_m:+.2f}'
        if display_value == '-0.00':
            display_value = '+0.00'
        return f'{display_value}m'

    def _on_distance_model_correction_state(self, message):
        if math.isfinite(message.data):
            self.event_queue.put((
                'distance_model_correction_state', float(message.data)))

    def _on_operation_state(self, message):
        # shoot_belt publishes all seven states (0..6) periodically with
        # transient-local durability. Record receipt time independently from
        # Tk event processing so a stalled GUI loop cannot refresh stale data.
        if message.data in (0, 1, 2, 3, 4, 5, 6):
            self.last_operation_state_time = time.monotonic()
            self.event_queue.put(('operation_state', int(message.data)))

    def _set_operation_state(self, state):
        state_display = {
            0: ('ERROR', '#e45b5b', 26),
            1: ('WAIT', '#e0b45b', 26),
            2: ('OK', '#55b878', 34),
            3: ('CANCELLED', '#e0b45b', 22),
            4: ('RESETTING', '#e0b45b', 22),
            5: ('RESET FAILED', '#e45b5b', 20),
            6: ('RESET REQUIRED', '#e0b45b', 19),
        }
        if state not in state_display:
            return

        text, color, font_size = state_display[state]
        self.operation_state = state
        self.operation_state_stale = False
        self.operation_state_var.set(text)
        self.operation_state_label.configure(
            fg=color, font=('Sans', font_size, 'bold'))
        # Use shoot_belt's RESETTING -> READY/RESET_FAILED transition as a
        # fallback if the Trigger service response is delayed or unavailable.
        if self.reset_request_in_flight:
            if state == 4:
                self.resetting_state_seen = True
            elif self.resetting_state_seen and state == 2:
                self._finish_reset_request(
                    self.reset_request_id, True,
                    'RESETTING -> READY state transition received')
            elif self.resetting_state_seen and state == 5:
                self._finish_reset_request(
                    self.reset_request_id, False,
                    'RESETTING -> RESET_FAILED state transition received')

        self._update_reset_button_state()
        self._update_operation_buttons_state()
        self._update_distance_correction_buttons_state()

    def _update_reset_button_state(self):
        reset_allowed = self.operation_state in (0, 3, 5, 6)
        enabled = (
            not self.operation_state_stale and
            reset_allowed and
            not self.reset_request_in_flight and
            not self.distance_model_correction_request_in_flight
        )
        self.reset_button.configure(
            state=tk.NORMAL if enabled else tk.DISABLED)

    def _set_reset_result(self, text, color='#d9dce0'):
        self.reset_result_label.configure(text=text, fg=color)

    def _cancel_reset_status_timer(self):
        if self.reset_status_after_id is not None:
            try:
                self.root.after_cancel(self.reset_status_after_id)
            except tk.TclError:
                pass
            self.reset_status_after_id = None

    def _clear_reset_status(self):
        self.reset_status_after_id = None
        if not self.reset_request_in_flight:
            self.reset_result_label.configure(text='')

    def _display_reset_result(self, success, message, service_error=False):
        """Display reset result temporarily without moving the RESET caption."""
        self.reset_request_in_flight = False
        self.resetting_state_seen = False
        if success:
            status_text = 'COMPLETE'
            status_color = '#55b878'
            display_duration_ms = 2500
            self.get_logger().info(
                f'Origin initialization succeeded: {message}')
        else:
            status_text = 'SERVICE ERROR' if service_error else 'FAILED'
            status_color = '#e45b5b'
            display_duration_ms = 5000
            self.get_logger().error(
                f'Origin initialization failed: {message}')

        self.reset_result_label.configure(
            text=status_text, fg=status_color)
        self._cancel_reset_status_timer()
        self.reset_status_after_id = self.root.after(
            display_duration_ms, self._clear_reset_status)
        self._update_reset_button_state()
        self._update_operation_buttons_state()

    def _send_brake(self):
        """Request brake mode through shoot_belt's existing stop topic."""
        message = Empty()
        self.stop_publisher.publish(message)
        self.get_logger().warning(
            f'Brake/stop request published to {self.stop_topic}')

    def _send_reset_origin(self):
        """Initialize only shoot_belt; belt_reload is not connected."""
        reset_allowed = self.operation_state in (0, 3, 5, 6)
        if (self.operation_state_stale or self.reset_request_in_flight or
                self.distance_model_correction_request_in_flight or
                not reset_allowed):
            return

        self._cancel_reset_status_timer()
        self.reset_request_id += 1
        request_id = self.reset_request_id
        self.resetting_state_seen = False
        self.reset_request_in_flight = True
        self.reset_button.configure(state=tk.DISABLED)
        self._update_operation_buttons_state()
        self._set_reset_result('RESETTING...', '#e0b45b')

        if not self.reset_origin_client.service_is_ready():
            self._finish_reset_request(
                request_id, False,
                f'shoot_belt reset service unavailable: {self.reset_origin_service_name}',
                service_error=True)
            return

        try:
            future = self.reset_origin_client.call_async(Trigger.Request())
            future.add_done_callback(
                lambda completed_future, request_id=request_id:
                    self._on_reset_origin_done(completed_future, request_id))
        except Exception as exc:
            self._finish_reset_request(
                request_id, False,
                f'shoot_belt service call failed: {exc}',
                service_error=True)

    def _on_reset_origin_done(self, future, request_id):
        try:
            response = future.result()
            self.event_queue.put((
                'shoot_reset_result',
                (request_id, bool(response.success), str(response.message))))
        except Exception as exc:
            self.event_queue.put(('shoot_reset_error', (request_id, str(exc))))

    def _finish_reset_request(
        self, request_id, success, message, service_error=False):
        if request_id != self.reset_request_id or not self.reset_request_in_flight:
            return
        self._display_reset_result(
            bool(success), str(message), service_error=service_error)

    def _send_operation(self, operation):
        # Do not allow setpoint changes while origin initialization is active.
        if (self.request_in_flight or self.reset_request_in_flight or
                self.distance_model_correction_request_in_flight or
                self.operation_state == 4):
            return
        if not self.client.service_is_ready():
            self.get_logger().warning(
                f'Control service is unavailable: {self.service_name}')
            return

        request = ManualCurrent.Request()
        request.operation = int(operation)
        self.request_in_flight = True
        self._update_operation_buttons_state()

        future = self.client.call_async(request)
        future.add_done_callback(self._on_service_done)
        # Report a stalled service response, but do not release the lock:
        # an INCREASE/DECREASE request may still have been applied server-side.
        self.operation_request_timeout_after_id = self.root.after(
            5000, self._on_operation_request_timeout)

    def _on_service_done(self, future):
        try:
            self.event_queue.put(('service_result', future.result()))
        except Exception as exc:
            self.event_queue.put(('service_error', str(exc)))

    def _send_target_distance(self, operation):
        if (self.operation_state_stale or self.operation_state is None or
                self.operation_state == 4 or self.reset_request_in_flight or
                self.target_distance_request_in_flight or
                self.distance_model_correction_request_in_flight):
            return
        if not self.target_distance_client.service_is_ready():
            self.get_logger().warning(
                'Target-distance service is unavailable: '
                f'{self.target_distance_service_name}')
            return

        request = TargetDistance.Request()
        request.operation = int(operation)
        self.target_distance_request_in_flight = True
        self._update_target_distance_buttons_state()
        self._update_distance_correction_buttons_state()
        try:
            future = self.target_distance_client.call_async(request)
            future.add_done_callback(self._on_target_distance_done)
            self.target_distance_request_timeout_after_id = self.root.after(
                5000, self._on_target_distance_request_timeout)
        except Exception as exc:
            self.target_distance_request_in_flight = False
            self.get_logger().error(f'Target-distance request failed: {exc}')
            self._update_target_distance_buttons_state()
            self._update_distance_correction_buttons_state()

    def _on_target_distance_done(self, future):
        try:
            self.event_queue.put(('target_distance_result', future.result()))
        except Exception as exc:
            self.event_queue.put(('target_distance_error', str(exc)))

    def _cancel_target_distance_request_timeout(self):
        if self.target_distance_request_timeout_after_id is not None:
            try:
                self.root.after_cancel(self.target_distance_request_timeout_after_id)
            except tk.TclError:
                pass
            self.target_distance_request_timeout_after_id = None

    def _on_target_distance_request_timeout(self):
        self.target_distance_request_timeout_after_id = None
        if self.target_distance_request_in_flight:
            self.get_logger().error(
                'Target-distance service response has not arrived after 5 seconds; '
                'the distance buttons remain disabled until the request outcome is known')

    def _update_target_distance_buttons_state(self):
        enabled = (
            not self.operation_state_stale and
            self.operation_state is not None and
            self.operation_state != 4 and
            not self.reset_request_in_flight and
            not self.target_distance_request_in_flight and
            not self.distance_model_correction_request_in_flight
        )
        state = tk.NORMAL if enabled else tk.DISABLED
        self.distance_up_button.configure(state=state)
        self.distance_down_button.configure(state=state)

    def _send_distance_model_correction(self, operation):
        if (self.operation_state_stale or self.operation_state is None or
                self.operation_state == 4 or self.reset_request_in_flight or
                self.request_in_flight or self.target_distance_request_in_flight or
                self.distance_model_correction_request_in_flight):
            return
        if not self.distance_model_correction_client.service_is_ready():
            self.get_logger().warning(
                'Distance-model correction service is unavailable: '
                f'{self.distance_model_correction_service_name}')
            return

        request = DistanceModelCorrection.Request()
        request.operation = int(operation)
        self.distance_model_correction_request_in_flight = True
        self._update_distance_correction_buttons_state()
        self._update_operation_buttons_state()
        self._update_target_distance_buttons_state()
        try:
            future = self.distance_model_correction_client.call_async(request)
            future.add_done_callback(self._on_distance_model_correction_done)
            self.distance_model_correction_timeout_after_id = self.root.after(
                5000, self._on_distance_model_correction_timeout)
        except Exception as exc:
            self.distance_model_correction_request_in_flight = False
            self.get_logger().error(
                f'Distance-model correction request failed: {exc}')
            self._update_distance_correction_buttons_state()
            self._update_operation_buttons_state()
            self._update_target_distance_buttons_state()

    def _on_distance_model_correction_done(self, future):
        try:
            self.event_queue.put((
                'distance_model_correction_result', future.result()))
        except Exception as exc:
            self.event_queue.put(('distance_model_correction_error', str(exc)))

    def _cancel_distance_model_correction_timeout(self):
        if self.distance_model_correction_timeout_after_id is not None:
            try:
                self.root.after_cancel(
                    self.distance_model_correction_timeout_after_id)
            except tk.TclError:
                pass
            self.distance_model_correction_timeout_after_id = None

    def _on_distance_model_correction_timeout(self):
        self.distance_model_correction_timeout_after_id = None
        if self.distance_model_correction_request_in_flight:
            self.get_logger().error(
                'Distance-model correction response has not arrived after '
                '5 seconds; correction buttons remain disabled until the '
                'request outcome is known')

    def _update_distance_correction_buttons_state(self):
        enabled = (
            not self.operation_state_stale and
            self.operation_state is not None and
            self.operation_state != 4 and
            not self.reset_request_in_flight and
            not self.request_in_flight and
            not self.target_distance_request_in_flight and
            not self.distance_model_correction_request_in_flight
        )
        state = tk.NORMAL if enabled else tk.DISABLED
        self.distance_correction_up_button.configure(state=state)
        self.distance_correction_down_button.configure(state=state)

    def _process_ros_events(self):
        try:
            while True:
                event, payload = self.event_queue.get_nowait()
                if event == 'current_state':
                    self.current_var.set(f'{payload:.2f} A')
                elif event == 'current_offset':
                    self.current_offset_var.set(f'{payload:+.1f} A')
                elif event == 'target_distance_state':
                    self.target_distance_var.set(f'{payload:.2f} m')
                elif event == 'distance_model_correction_state':
                    self.distance_model_correction_var.set(
                        self._format_distance_model_correction(payload))
                elif event == 'target_distance_result':
                    self.target_distance_request_in_flight = False
                    self._cancel_target_distance_request_timeout()
                    if payload.success and math.isfinite(payload.distance_m):
                        self.target_distance_var.set(f'{payload.distance_m:.2f} m')
                        self.get_logger().info(
                            f'Target distance updated: {payload.distance_m:.2f} m')
                    else:
                        self.get_logger().warning(
                            f'Target distance rejected: {payload.message}')
                    self._update_target_distance_buttons_state()
                    self._update_distance_correction_buttons_state()
                elif event == 'target_distance_error':
                    self.target_distance_request_in_flight = False
                    self._cancel_target_distance_request_timeout()
                    self.get_logger().error(
                        f'Target-distance service call failed: {payload}')
                    self._update_target_distance_buttons_state()
                    self._update_distance_correction_buttons_state()
                elif event == 'distance_model_correction_result':
                    self.distance_model_correction_request_in_flight = False
                    self._cancel_distance_model_correction_timeout()
                    if payload.success:
                        if math.isfinite(payload.correction_m):
                            self.distance_model_correction_var.set(
                                self._format_distance_model_correction(
                                    payload.correction_m))
                        if math.isfinite(payload.current_a):
                            self.current_var.set(f'{payload.current_a:.2f} A')
                        if math.isfinite(payload.target_distance_m):
                            self.target_distance_var.set(
                                f'{payload.target_distance_m:.2f} m')
                        self.get_logger().info(
                            'Distance model correction succeeded: '
                            f'total={payload.correction_m:+.3f} m, '
                            f'target={payload.target_distance_m:.3f} m, '
                            f'current={payload.current_a:.2f} A')
                    else:
                        self.get_logger().warning(
                            f'Distance model correction rejected: {payload.message}')
                    self._update_distance_correction_buttons_state()
                    self._update_operation_buttons_state()
                    self._update_target_distance_buttons_state()
                elif event == 'distance_model_correction_error':
                    self.distance_model_correction_request_in_flight = False
                    self._cancel_distance_model_correction_timeout()
                    self.get_logger().error(
                        f'Distance-model correction service call failed: {payload}')
                    self._update_distance_correction_buttons_state()
                    self._update_operation_buttons_state()
                    self._update_target_distance_buttons_state()
                elif event == 'operation_state':
                    self._set_operation_state(payload)
                elif event == 'service_result':
                    self.request_in_flight = False
                    self._cancel_operation_request_timeout()
                    self._update_operation_buttons_state()
                    if math.isfinite(payload.current_a):
                        self.current_var.set(f'{payload.current_a:.2f} A')
                    if payload.success:
                        self.get_logger().info(
                            f'Current setpoint updated: {payload.current_a:.2f} A')
                    else:
                        self.get_logger().warning(
                            f'Current setting rejected: {payload.message}')
                elif event == 'service_error':
                    self.request_in_flight = False
                    self._cancel_operation_request_timeout()
                    self._update_operation_buttons_state()
                    self.get_logger().error(
                        f'Manual-current service call failed: {payload}')
                elif event == 'shoot_reset_result':
                    request_id, success, message = payload
                    self._finish_reset_request(request_id, success, message)
                elif event == 'shoot_reset_error':
                    request_id, error = payload
                    self._finish_reset_request(
                        request_id, False,
                        f'shoot_belt reset service error: {error}',
                        service_error=True)
        except queue.Empty:
            pass

        self._check_operation_state_timeout()
        self.root.after(50, self._process_ros_events)

    def _check_operation_state_timeout(self):
        if self.operation_state_stale or self.last_operation_state_time is None:
            return
        elapsed = time.monotonic() - self.last_operation_state_time
        if elapsed <= self.operation_state_timeout_sec:
            return

        # A cached transient-local value is not proof that the controller is
        # still alive. Treat a silent state publisher as unknown, not ERROR:
        # ERROR would incorrectly enable the physical RESET operation.
        self.operation_state_stale = True
        self.operation_state = None
        self.operation_state_var.set('NO LINK')
        self.operation_state_label.configure(
            fg='#9aa0a6', font=('Sans', 24, 'bold'))
        self.get_logger().error(
            'shoot_belt operation-state updates timed out; '
            'RESET and manual controls are disabled until state updates resume')
        self._update_reset_button_state()
        self._update_operation_buttons_state()

    def _update_operation_buttons_state(self):
        # RESETTING has priority over a manual-service completion event.
        # Unknown/stale state is not treated as an available operating state.
        enabled = (
            not self.operation_state_stale and
            self.operation_state is not None and
            not self.request_in_flight and
            not self.reset_request_in_flight and
            not self.distance_model_correction_request_in_flight and
            self.operation_state != 4
        )
        state = tk.NORMAL if enabled else tk.DISABLED
        for button in (*self.fixed_buttons, self.up_button, self.down_button):
            button.configure(state=state)
        self._update_target_distance_buttons_state()
        self._update_distance_correction_buttons_state()

    def _cancel_operation_request_timeout(self):
        if self.operation_request_timeout_after_id is not None:
            try:
                self.root.after_cancel(self.operation_request_timeout_after_id)
            except tk.TclError:
                pass
            self.operation_request_timeout_after_id = None

    def _on_operation_request_timeout(self):
        self.operation_request_timeout_after_id = None
        if self.request_in_flight:
            self.get_logger().error(
                'Manual-current service response has not arrived after 5 seconds; '
                'operation buttons remain disabled because the request outcome is unknown')

    def toggle_full_screen(self):
        current = bool(self.root.attributes('-fullscreen'))
        self.root.attributes('-fullscreen', not current)

    def close_window(self):
        try:
            self.root.quit()
            self.root.destroy()
        except tk.TclError:
            pass

    def run_gui(self):
        self.root.mainloop()


def _spin_ros(node):
    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        pass


def main(args=None):
    rclpy.init(args=args)
    node = None
    spin_thread = None
    try:
        node = TargetGui()
        spin_thread = threading.Thread(
            target=_spin_ros, args=(node,), daemon=True)
        spin_thread.start()
        node.run_gui()
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if spin_thread is not None:
            spin_thread.join(timeout=1.0)


if __name__ == '__main__':
    main()
