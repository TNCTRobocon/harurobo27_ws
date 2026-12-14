#!/usr/bin/env python3
"""Logging-only receiver for local GUI/service integration tests."""

import rclpy
from rclpy.node import Node
from weed_pointer.srv import SetSelection


class SelectionReceiverExample(Node):
    def __init__(self):
        super().__init__('weed_pointer_example_receiver')
        self.service = self.create_service(
            SetSelection,
            '/weed_pointer/set_selection',
            self.handle_selection,
        )
        self.get_logger().info(
            'Example selection receiver ready: /weed_pointer/set_selection'
        )

    def handle_selection(self, request, response):
        pairs = list(zip(
            request.selected_area_ids,
            request.selected_cell_ids,
        ))
        self.get_logger().info(
            'Selection received: opposite_court=%s, cells=%s'
            % (request.opposite_court, pairs)
        )
        response.success = True
        response.message = 'Example receiver accepted %d cells.' % len(pairs)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = SelectionReceiverExample()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
