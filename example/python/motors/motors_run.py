import signal
import time

from hightorque_robot import Robot


exit_flag = False


def signal_handler(signum, frame):
    global exit_flag
    exit_flag = True


def main():
    kControlPeriod = 0.001
    signal.signal(signal.SIGINT, signal_handler)

    # 入口 YAML 决定要创建的 CAN 通道和电机列表，路径相对于当前工作目录。
    robot = Robot("../robot_param/robot_config.yaml")

    pos = 0.314
    tick = time.monotonic()
    next_tick = time.monotonic()
    while not exit_flag:
        # 每秒翻转一次位置目标，在 ±0.314 rad 之间切换。
        if time.monotonic() - tick >= 1.0:
            tick = time.monotonic()
            pos *= -1

        for motor in robot.motors:
            motor.pos_vel_acc(pos, 0.314, 3.14)
        # 填好本轮各电机的命令后，再统一发送。
        robot.send()

        for motor in robot.motors:
            state = motor.get_motor_state()
            print(
                "ID: {:2d}, mode: {:2d}, fault: {:2d}, pos: {:2.3f}, "
                "vel: {:2.3f}, tor: {:2.3f}".format(
                    motor.get_id(),
                    state.mode,
                    state.fault,
                    state.position,
                    state.velocity,
                    state.torque,
                )
            )

        # 在上一周期的计划时刻上累加 1 ms，避免把处理时间叠加到周期里。
        next_tick += kControlPeriod
        time.sleep(max(0.0, next_tick - time.monotonic()))

    # Ctrl+C 结束循环后，准备并发送停机命令。
    robot.stop()
    robot.send()


if __name__ == "__main__":
    main()
