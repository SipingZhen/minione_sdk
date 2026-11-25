import signal
import time

from hightorque_robot import CanPort


exit_flag = False


def signal_handler(signum, frame):
    global exit_flag
    exit_flag = True


def main():
    kControlPeriod = 0.001
    signal.signal(signal.SIGINT, signal_handler)

    # 通道编号为 1，第二个参数列出本例要访问的电机 ID。
    can_port = CanPort(1, [1])

    next_tick = time.monotonic()

    # 循环中发送状态查询，并打印接收线程维护的最新反馈缓存。
    while not exit_flag:
        can_port.request_motor_state()

        for item in can_port.map_motors_state.items():
            id = item[0]
            motor = item[1]
            print(
                "ID: {:2d}, mode: {:2d}, fault: {:2d}, pos: {:2.3f}, "
                "vel: {:2.3f}, tor: {:2.3f}".format(
                    int(id),
                    motor.mode,
                    motor.fault,
                    motor.position,
                    motor.velocity,
                    motor.torque,
                )
            )

        # 在上一周期的计划时刻上累加 1 ms，避免把处理时间叠加到周期里。
        next_tick += kControlPeriod
        time.sleep(max(0.0, next_tick - time.monotonic()))

    # Ctrl+C 结束循环后，准备并发送停机命令。
    can_port.stop()
    can_port.send()


if __name__ == "__main__":
    main()
