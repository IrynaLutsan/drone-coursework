"""records the container desktop in simulation time, so the drone moves at its real speed"""
import argparse
import signal

import cv2
import numpy as np
from PIL import ImageGrab
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output')
    parser.add_argument('--fps', type=int, default=15)
    options = parser.parse_args()
    # the ros signal handler is off so that the video file is always closed
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = rclpy.create_node('screen_recorder')
    running = [True]
    signal.signal(signal.SIGINT, lambda *_: running.clear())
    signal.signal(signal.SIGTERM, lambda *_: running.clear())
    clock = []
    node.create_subscription(
        Clock, '/clock', lambda m: clock.append(m.clock.sec + m.clock.nanosec * 1e-9),
        qos_profile_sensor_data)
    writer = started = None
    frames = 0
    while running:
        rclpy.spin_once(node, timeout_sec=0.2)
        if not clock:
            continue
        now = clock[-1]
        clock[:] = [now]
        started = now if started is None else started
        due = int((now - started) * options.fps) + 1 - frames
        if due <= 0:
            continue
        image = cv2.cvtColor(np.array(ImageGrab.grab(xdisplay='').convert('RGB'), copy=True), cv2.COLOR_RGB2BGR)
        if writer is None:
            size = image.shape[1], image.shape[0]
            writer = cv2.VideoWriter(options.output, cv2.VideoWriter_fourcc(*'mp4v'),
                                     options.fps, size)
        for _ in range(due):
            writer.write(image)
        frames += due
    if writer is not None:
        writer.release()
    saved = int(cv2.VideoCapture(options.output).get(cv2.CAP_PROP_FRAME_COUNT))
    print(f'{saved} of {frames} frames, {frames / options.fps:.1f} s of simulation')
    raise SystemExit(0 if frames and saved == frames else 1)


if __name__ == '__main__':
    main()
