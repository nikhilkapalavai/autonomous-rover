"""A prompt for typing commands to the rover.

    ros2 run rover_nav talk
"""

import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

EXAMPLES = """Try:
  explore the room
  save this place as desk
  come back
  go to the desk, wait 5 seconds, then come back
  follow me
  stop
Type quit to leave."""


def main():
    rclpy.init()
    node = Node('talk')
    commands = node.create_publisher(String, 'command', 10)
    node.create_subscription(String, 'say', lambda m: print(f'\rRover: {m.data}\nYou: ', end='',
                                                            flush=True), 10)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    print(EXAMPLES)
    while True:
        try:
            text = input('You: ').strip()
        except (EOFError, KeyboardInterrupt):
            break
        if text.lower() in ('quit', 'exit'):
            break
        if text:
            commands.publish(String(data=text))
    rclpy.try_shutdown()
