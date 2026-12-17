#!/usr/bin/env python3
"""Logging-only receiver for local GUI/service integration tests."""

import rclpy
from rclpy.node import Node
from weed_pointer.srv import SetDiceFaces, SetSelection


class SelectionReceiverExample(Node):
    def __init__(self):
        super().__init__('weed_pointer_example_receiver')
        self.service = self.create_service(
            SetSelection,
            '/weed_pointer/set_selection',
            self.handle_selection,
        )
        self.dice_service = self.create_service(
            SetDiceFaces,
            '/weed_pointer/set_dice_faces',
            self.handle_dice_faces,
        )
        self.get_logger().info(
            'Example receivers ready: /weed_pointer/set_selection and '
            '/weed_pointer/set_dice_faces'
        )

    def handle_dice_faces(self, request, response):
        self.get_logger().info(
            'Dice faces received: left=%d, right=%d'
            % (request.left_face, request.right_face)
        )
        response.success = True
        response.message = (
            'Example receiver accepted left=%d, right=%d.'
            % (request.left_face, request.right_face)
        )
        return response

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
