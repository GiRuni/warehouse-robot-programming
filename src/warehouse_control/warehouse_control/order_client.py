import argparse
import random
import sys
import time

import rclpy
from rclpy.utilities import remove_ros_args
from warehouse_interfaces.srv import CancelOrder, SubmitOrder

STATIONS = ['A', 'B', 'C']


def build_parser():
    parser = argparse.ArgumentParser(prog='order_client',
                                     description='Send orders to the warehouse robot')
    sub = parser.add_subparsers(dest='command', required=True)

    submit = sub.add_parser('submit', help='send one order')
    submit.add_argument('pickup')
    submit.add_argument('dropoff')

    cancel = sub.add_parser('cancel', help='cancel an order')
    cancel.add_argument('order_id', type=int)

    rnd = sub.add_parser('random', help='send random orders')
    rnd.add_argument('--count', type=int, default=5)
    rnd.add_argument('--period', type=float, default=5.0, help='seconds between orders')
    return parser


def call(node, client, request):
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
    return future.result()


def submit_order(node, client, pickup, dropoff):
    request = SubmitOrder.Request()
    request.pickup_station = pickup
    request.dropoff_station = dropoff
    response = call(node, client, request)
    if response is None:
        print('no answer from /submit_order')
    elif response.accepted:
        print(f'order {response.order_id} accepted: {pickup} -> {dropoff}')
    else:
        print(f'order {pickup} -> {dropoff} refused: {response.message}')


def main():
    args = build_parser().parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = rclpy.create_node('order_client')
    try:
        if args.command == 'cancel':
            client = node.create_client(CancelOrder, 'cancel_order')
            if not client.wait_for_service(timeout_sec=5.0):
                print('/cancel_order is not available: is order_manager running?')
                return
            request = CancelOrder.Request()
            request.order_id = args.order_id
            response = call(node, client, request)
            if response is None:
                print('no answer from /cancel_order')
            else:
                print(('OK: ' if response.success else 'NOT canceled: ') + response.message)
        else:
            client = node.create_client(SubmitOrder, 'submit_order')
            if not client.wait_for_service(timeout_sec=5.0):
                print('/submit_order is not available: is order_manager running?')
                return
            if args.command == 'submit':
                submit_order(node, client, args.pickup, args.dropoff)
            else:
                for i in range(args.count):
                    pickup, dropoff = random.sample(STATIONS, 2)
                    submit_order(node, client, pickup, dropoff)
                    if i < args.count - 1:
                        time.sleep(args.period)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
