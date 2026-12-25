"""One operator-authorized bench pulse through the course Runtime."""
import select
import secrets
import signal
import sys
import termios
import time

import rclpy
from ardupilot_msgs.srv import ArmMotors, ModeSwitch
from geometry_msgs.msg import TwistStamped
from rclpy.signals import SignalHandlerOptions
from robocar_runtime.runtime import Runtime, body_velocity, yaw_from_quaternion
from std_srvs.srv import SetBool, Trigger
from wheel_guard import WheelGuard, WheelLink


# Requested speed in m/s and maximum duration in seconds. EKF and runtime
# watchdogs can end a pulse earlier if motion or control is not confirmed.
PULSES = {
    'START': (.05, .8), 'START5': (.075, 5.), 'START10': (.10, 10.),
    'REVERSE': (-.075, 2.),
    'BOOST': (.075, 1.), 'POWER': (.10, 1.),
}


def spin(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(runtime, timeout_sec=min(.02, max(0., end-time.monotonic())))


def request(client, req, timeout=1.):
    future = client.call_async(req)
    rclpy.spin_until_future_complete(runtime, future, timeout_sec=timeout)
    if not future.done():
        raise RuntimeError('Нет ответа сервиса')
    return future.result()


def exclusive():
    return (runtime.count_publishers('/ap/cmd_vel') == 1 and
            runtime.count_subscribers('/ap/cmd_vel') == 1 and
            runtime.count_publishers('/cmd_vel') == 0 and
            runtime.count_publishers(topic) == 1 and runtime.count_subscribers(topic) == 1 and
            runtime.count_publishers('/ap/status') == 1 and runtime.count_publishers('/odom') == 1)


def prompt(word, seconds, *alternatives):
    termios.tcflush(sys.stdin, termios.TCIFLUSH)
    choices = (word, *alternatives)
    print(f'Введите {" или ".join(choices)} в течение {seconds} с. Enter без текста — отмена.', flush=True)
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        spin(.05)
        if select.select([sys.stdin], [], [], 0)[0]:
            line = sys.stdin.readline().strip()
            if line in choices and time.monotonic() < end and exclusive():
                return line
            break
    raise SystemExit('Отмена или тайм-аут')


def require_state(mode, armed):
    s = runtime.status
    if (not s or s.vehicle_type != 1 or s.armed != armed or s.mode != mode or
            s.failsafe or time.monotonic() - runtime.status_received > 1.5):
        raise RuntimeError(f'Не подтверждено mode={mode}, armed={armed}: {s}')


def prearm(client):
    require_state(15, False)
    if runtime.readiness_problems() != ['Rover is Disarmed']:
        raise RuntimeError(runtime.readiness_problems())
    response = request(client, Trigger.Request(), 3.)
    if not response.success:
        raise RuntimeError('PreArm отказал: ' + response.message)
    require_state(15, False)


def run():
    global topic
    topic = prefix + '/cmd'
    pub = runtime.create_publisher(TwistStamped, topic, 1)
    enable = runtime.create_client(SetBool, prefix + '/enable')
    check = runtime.create_client(Trigger, prefix + '/ready')
    arm = runtime.create_client(ArmMotors, '/ap/arm_motors')
    pre = runtime.create_client(Trigger, '/ap/prearm_check')
    spin(4)
    if not arm.service_is_ready() or not pre.service_is_ready():
        raise RuntimeError('Не обнаружены сервисы Arm или PreArm')
    if not exclusive():
        raise RuntimeError('Проверьте состав ROS-графа, другие издатели или отсутствие AP')
    if not enable.service_is_ready() or not check.service_is_ready():
        raise RuntimeError('Сервисы runtime недоступны')
    status = runtime.status
    if status is None or time.monotonic() - runtime.status_received > 1.5:
        raise SystemExit('Запуск отменён: нет свежего /ap/status. Проверьте real-agent.')
    mode_name = {0: 'Manual', 4: 'Hold', 15: 'Guided'}.get(status.mode, str(status.mode))
    print(f'Pixhawk: {mode_name}, {"Armed" if status.armed else "Disarmed"}, '
          f'failsafe={list(status.failsafe)}', flush=True)
    if status.vehicle_type != 1 or status.armed or status.mode != 4 or status.failsafe:
        raise SystemExit('Запуск отменён. Требуется Rover в Disarmed + Hold без failsafe. '
                         'Не снимайте Safety до приглашения GUIDED.')
    result = request(check, Trigger.Request())
    print('Начальный контроль:', result.message, flush=True)
    expected = {'Rover is Disarmed', 'Rover mode=4, expected Guided=15'}
    if set(result.message.split('; ')) != expected:
        raise RuntimeError('Не пройдена начальная проверка runtime')
    if wheels:
        # Run the same USB/SSH path before any request for Guided or Arm.
        print('Проверка энкодеров без тяги. Оба колеса должны стоять.')
        stamp, initial = wheels.fresh(spin)
        last = time.monotonic()
        count = 0
        while count < (10 if dry else 2):
            require_state(4, False)
            spin(.05)
            sample = wheels.poll()
            now = time.monotonic()
            if now - last > 1.2:
                raise RuntimeError('Потеря данных WHEEL_DISTANCE')
            if sample is None:
                continue
            current, pair = sample
            if not 750_000 <= current - stamp <= 1_200_000:
                raise RuntimeError('Нарушен период WHEEL_DISTANCE')
            if any(abs(x-y) >= .002 for x, y in zip(pair, initial)):
                raise RuntimeError('До старта обнаружено вращение')
            stamp, last = current, now
            count += 1
            print(f'{count} с. WENC1={pair[0]:+.5f} м, WENC2={pair[1]:+.5f} м')
        require_state(4, False)
    if dry:
        print('Диагностика завершена без разрешения тяги')
        return
    print('Только стенд. Колёса вывешены, руки и провода убраны, аварийный останов доступен.')
    if wheels:
        print('Подтвердите исправность привода, подставку и проверенный аварийный останов.')
        prompt('STAND', 60)
        wheels.fresh(spin)
    print('В Disarmed разрешите выходы прозрачной кнопкой Safety (горит постоянно).')
    prompt('GUIDED', 90)
    require_state(4, False)
    if set(runtime.readiness_problems()) != expected:
        raise RuntimeError(runtime.readiness_problems())
    try:
        mode = request(runtime.mode_client, ModeSwitch.Request(mode=15), 2.)
        if not mode.status or mode.curr_mode != 15:
            raise RuntimeError('Guided отклонён')
        spin(1.2)
        prearm(pre)
        print('Guided и PreArm подтверждены. ARM разрешит работу двигателей.')
        prompt('ARM', 30)
        prearm(pre)
        if wheels:
            wheels.fresh(spin)
            require_state(15, False)
            if not exclusive() or runtime.readiness_problems() != ['Rover is Disarmed']:
                raise RuntimeError('Изменение готовности перед Arm')
        if not request(arm, ArmMotors.Request(arm=True), 3.).result:
            raise RuntimeError('Arm отклонён')
        spin(2.)
        require_state(15, True)
        if not runtime.ready():
            raise RuntimeError(runtime.readiness_problems())
        if wheels:
            print('RUN10 — вперёд 0,10 м/с до 10 с. Enter — немедленный запрос останова.')
            prompt('RUN10', 15)
            pulse(pub, check, enable, 'RUN10')
            return
        print('Назад: REVERSE — −0,075 м/с на 2 с.')
        print('Вперёд: START10 — 0,10 м/с до 10 с. START5 — 0,075 м/с на 5 с.')
        print('START — 0,05 м/с на 0,8 с.')
        print('BOOST — вперёд 0,10 м/с первые 0,65 с, затем 0,075 м/с до 1 с.')
        print('POWER — вперёд 0,10 м/с в течение 1 с, без повтора.')
        print('Во время теста Enter — остановка. Затем запросы Hold и Disarm.')
        choice = prompt('START', 15, *(name for name in PULSES if name != 'START'))
        pulse(pub, check, enable, choice)
    finally:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)
        try:
            if runtime.status.armed and runtime.status.mode == 15:
                runtime.stop_control('bench cancel', explicit=True)
                spin(1.)
            if not request(arm, ArmMotors.Request(arm=False), 3.).result:
                raise RuntimeError('Disarm отклонён')
            spin(1.)
            if not runtime.status.armed and runtime.status.mode == 15:
                request(runtime.mode_client, ModeSwitch.Request(mode=4), 2.)
                spin(1.)
            require_state(4, False)
            print('Hold и Disarmed подтверждены.')
        except Exception:
            print('Останов не подтверждён! Аппаратный останов, Safety и Disarm.', file=sys.stderr)
            raise


def forward_estimate():
    q = runtime.pose.pose.orientation
    v = runtime.twist.twist.linear
    return body_velocity(v.x, v.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))[0]


def pulse(pub, check, enable, choice):
    speed, duration = (.10, 10.) if wheels and choice == 'RUN10' else PULSES[choice]
    profile = '0,10 → 0,075' if choice == 'BOOST' else f'{speed:g}'
    print(f'Выбрано {choice} — задание {profile} м/с, до {duration:g} с.', flush=True)
    direction = -1 if speed < 0 else 1
    require_state(15, True)
    result = request(check, Trigger.Request())
    if not result.success:
        raise RuntimeError(result.message)
    if wheels:
        stamp, pair = wheels.fresh(spin)
        guard = WheelGuard(time.monotonic(), stamp, pair)
        require_state(15, True)
        if not exclusive() or not runtime.ready() or select.select([sys.stdin], [], [], 0)[0]:
            raise RuntimeError('Отмена перед началом движения')
    try:
        result = request(enable, SetBool.Request(data=True), .5)
        if not result.success:
            raise RuntimeError(result.message)
        if wheels and time.monotonic() - guard.last_time > .15:
            raise RuntimeError('Задержка разрешения тяги')
        start = last_motion = time.monotonic()
        deadline = start + duration
        next_print = start + .5
        while time.monotonic() < deadline:
            if select.select([sys.stdin], [], [], 0)[0]:
                print('Остановлено оператором.')
                break
            if not runtime.control_owned or not runtime.ready() or not exclusive():
                raise RuntimeError('Потеря готовности')
            if wheels:
                try:
                    sample = wheels.poll()
                    distances = guard.update(time.monotonic(), sample)
                    if distances is not None:
                        a, b = distances
                        print(f'WENC1={a:+.4f} м, WENC2={b:+.4f} м', flush=True)
                except (OSError, RuntimeError) as error:
                    print(f'Останов по энкодерам — {error}', flush=True)
                    break
                if select.select([sys.stdin], [], [], 0)[0] or not runtime.ready():
                    break
            now = time.monotonic()
            vx = forward_estimate()
            # EKF velocity is an estimate, not per-wheel tachometry.
            if direction * vx >= .01:
                last_motion = now
            if choice != 'START10' and now - last_motion >= 1.5:
                print('Останов: EKF не подтверждает движение в заданном направлении 1,5 с.')
                break
            if now >= next_print:
                print(f'{now-start:.1f} с, оценка EKF {vx:+.3f} м/с', flush=True)
                next_print += .5
            now = time.monotonic()
            if now >= deadline:
                break
            cmd = TwistStamped()
            cmd.header.frame_id = 'base_link'
            cmd.header.stamp = runtime.get_clock().now().to_msg()
            # One fixed start window. Never retrigger on a stalled wheel.
            cmd.twist.linear.x = .10 if choice == 'BOOST' and now - start < .65 else speed
            pub.publish(cmd)
            spin(min(.05, max(0., deadline-time.monotonic())))
    finally:
        # Keep spinning until Hold is confirmed, even on terminal disconnect.
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)
        runtime.stop_control('bench end', explicit=True)
        spin(2.)
        if (not runtime.hold_observed or runtime.status.mode != 4 or
                time.monotonic() - runtime.status_received > 1.5):
            raise RuntimeError('Hold не подтверждён! Аварийный останов, Safety и Disarm')
        print('Hold подтверждён.')


if __name__ == '__main__':
    wheels = None
    if len(sys.argv) == 3 and sys.argv[1] in ('real-wheel-check', 'real-wheel-test'):
        if len(sys.argv[2]) != 24 or any(c not in '0123456789abcdef' for c in sys.argv[2]):
            raise SystemExit('Неверный идентификатор USB')
        wheels = WheelLink(sys.argv[2])
        dry = sys.argv[1] == 'real-wheel-check'
    elif sys.argv[1:] in (['real-bench-check'], ['real-motor-test']):
        dry = sys.argv[1] == 'real-bench-check'
    else:
        raise SystemExit('Неверный режим')
    if not dry and not sys.stdin.isatty():
        raise SystemExit('Требуется интерактивный терминал')
    prefix = '/bench_' + secrets.token_hex(8)
    rclpy.init(args=['bench', '--ros-args', '-p', 'ap_estimator_verified:=true',
                      '-r', '/cmd_vel:=' + prefix + '/cmd',
                      '-r', '/robocar/enable_control:=' + prefix + '/enable',
                      '-r', '/robocar/check_ready:=' + prefix + '/ready'],
               signal_handler_options=SignalHandlerOptions.NO)
    runtime = Runtime()
    def abort(*_):
        raise KeyboardInterrupt()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, abort)
    try:
        run()
    finally:
        if not dry:
            print('Проверьте Disarmed и Hold. Заблокируйте выходы кнопкой Safety (мигает).')
        runtime.destroy_node()
        rclpy.shutdown()
