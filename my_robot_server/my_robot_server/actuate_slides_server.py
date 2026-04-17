import time

import rclpy
import serial
from rclpy.node import Node
from rclpy.action import ActionServer

from my_robot_interfaces.action import ActuateSlides


class ActuateSlidesServer(Node):

    def __init__(self):
        super().__init__('actuate_slides_server')

        self.ser = serial.Serial('/dev/ttyACM0', 115200, timeout=1)

        self.ser.setDTR(False)
        time.sleep(0.1)
        self.ser.setDTR(True)

        time.sleep(2)

        self._action_server = ActionServer(
            self,
            ActuateSlides,
            'actuate_slides',
            self.execute_callback
        )

        self.current_position = None
        self.ready = False
        self.create_timer(0.1, self.check_ready)

    def check_ready(self):
        if self.ready:
            return

        if self.ser.in_waiting:
            line = self.ser.readline().decode(errors='replace').strip()
            if line:
                self.get_logger().info(f"Arduino boot: {line}")

                if line == "READY":
                    self.get_logger().info("Arduino is READY")
                    self.ready = True

    def _read_serial_responses(
        self, goal_handle, target_positions, feedback_msg, timeout_s=300.0
    ):
        """Read lines until DONE. Sleeps briefly when no bytes are waiting to avoid busy-waiting."""
        deadline = time.monotonic() + timeout_s
        while True:
            if time.monotonic() > deadline:
                self.get_logger().error(
                    'Timed out waiting for Arduino DONE (possible disconnect or crash).'
                )
                return False

            if self.ser.in_waiting:
                response = self.ser.readline().decode(errors='replace').strip()
                if not response:
                    continue

                self.get_logger().info(f"Arduino says: {response}")

                if response.startswith("PROGRESS:"):
                    try:
                        progress_percent = float(response.split(":", 1)[1])
                    except ValueError:
                        self.get_logger().warn(f"Invalid progress message: {response}")
                        continue

                    feedback_msg.current_positions = target_positions
                    feedback_msg.state = "MOVING"
                    feedback_msg.progress = max(0.0, min(1.0, progress_percent / 100.0))
                    feedback_msg.limit_switches = [False, False, False, False]
                    feedback_msg.error_code = 0
                    goal_handle.publish_feedback(feedback_msg)
                    continue

                if response == "DONE" or response == "HOMING DONE":
                    feedback_msg.current_positions = target_positions
                    feedback_msg.state = "DONE"
                    feedback_msg.progress = 1.0
                    feedback_msg.limit_switches = [False, False, False, False]
                    feedback_msg.error_code = 0
                    goal_handle.publish_feedback(feedback_msg)
                    return True

                continue

            time.sleep(0.01)

    def execute_callback(self, goal_handle):
        if not self.ready:
            self.get_logger().warn("Arduino not ready yet!")
            goal_handle.abort()
            result = ActuateSlides.Result()
            result.success = False
            result.message = "Arduino not ready"
            return result

        self.get_logger().info('Received goal')

        self.get_logger().info('STEP 1')
        command = goal_handle.request.command.strip().upper()
        self.get_logger().info(f"RAW COMMAND DEBUG: {repr(command)}")
        self.get_logger().info('STEP 2')
        target_positions = goal_handle.request.target_positions
        speed = goal_handle.request.speed

        self.get_logger().info(f'Command: {command}')
        self.get_logger().info(f'Target positions: {target_positions}')
        self.get_logger().info(f'Speed: {speed}')

        feedback_msg = ActuateSlides.Feedback()
        result = ActuateSlides.Result()

        if command == "MOVE":
            steps_per_mm = 100

            steps = [int(p * steps_per_mm) for p in target_positions]
            cmd_str = (
                f"MOVE,{steps[0]},{steps[1]},{steps[2]},{steps[3]},{float(speed)}\n"
            )

            self.get_logger().info(f"Sending to Arduino: {cmd_str}")
            self.ser.write(cmd_str.encode())

            if not self._read_serial_responses(
                goal_handle, target_positions, feedback_msg
            ):
                goal_handle.abort()
                result.success = False
                result.message = "Timed out waiting for Arduino"
                result.final_positions = target_positions
                return result

            goal_handle.succeed()
            self.current_position = [float(x) for x in target_positions]
            result.success = True
            result.message = "Motion completed"
            result.final_positions = target_positions
            return result

        elif command == "HOME":
            self.get_logger().info('STEP 3 - entering HOME block')

            if self.current_position is None:
                self.get_logger().warn("Position unknown → using HOME_DUAL")
                cmd_str = "HOME_DUAL\n"
                self.get_logger().info(
                    f'Sending to Arduino: {cmd_str.strip()}'
                )
            else:
                self.get_logger().info(f"Current stored pos: {self.current_position}")
                steps_per_mm = 100
                current_pos = int(round(self.current_position[0] * steps_per_mm))
                current_pos = max(0, min(2000, current_pos))

                if current_pos < 900:
                    cmd_str = "HOME_FORWARD\n"
                elif current_pos > 1100:
                    cmd_str = "HOME_BACK\n"
                else:
                    cmd_str = "HOME_DUAL\n"
                self.get_logger().info(
                    f'Sending to Arduino (pos={current_pos}): {cmd_str.strip()}'
                )
            time.sleep(0.1)
            self.ser.write(cmd_str.encode())
            self.ser.flush()
            self.get_logger().info('STEP 4 - sent HOME')
            home_positions = [0.0, 0.0, 0.0, 0.0]
            self.get_logger().info('STEP 5 - before read')
            if not self._read_serial_responses(
                goal_handle, home_positions, feedback_msg
            ):
                goal_handle.abort()
                result.success = False
                result.message = "Timed out waiting for Arduino during HOME"
                result.final_positions = target_positions
                return result

            goal_handle.succeed()
            self.current_position = [float(x) for x in home_positions]
            result.success = True
            result.message = "Homing completed"
            result.final_positions = home_positions
            return result

        else:
            goal_handle.abort()
            result.success = False
            result.message = f"Unsupported command: {command}"
            result.final_positions = target_positions
            return result


def main(args=None):
    rclpy.init(args=args)

    node = ActuateSlidesServer()
    rclpy.spin(node)

    rclpy.shutdown()


if __name__ == '__main__':
    main()
