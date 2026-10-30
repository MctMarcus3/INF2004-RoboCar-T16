"""Check compiled startup dependencies for IMU isolation and mode conflicts."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
compiler = shlex.split(os.environ.get('CC', 'cc'))
base = compiler + shlex.split(os.environ.get('CFLAGS', '')) + ['-std=c11', '-Wall', '-Wextra', '-Werror',
    '-I' + str(root/'tests/stubs'), '-I' + str(root/'app_program'),
    '-I' + str(root/'config'), '-DROBOT_BUDDY4_IMU_TEST=1',
    '-DROBOT_OFFLINE_TEST=1', '-DROBOT_WHEEL_SPEED_TEST=0']
with tempfile.TemporaryDirectory() as directory:
    obj = Path(directory)/'startup.o'
    for smp in (0, 1):
        subprocess.run(base + [f'-DTK_SUPPORT_SMP={smp}', '-c',
            str(root/'app_program/app_main.c'), '-o', str(obj)], check=True)
        symbols = subprocess.check_output(['nm', '-u', str(obj)], text=True)
        for required in ('buddy4_task', 'buddy4_diagnostics_task', 'motor_stop', 'robot_shared_init', 'encoder_init'):
            assert required in symbols, (smp, required, symbols)
        for forbidden in ('robocar_motion_task', 'perception_task',
                          'telemetry_mqtt_task', 'display_task', 'ultrasonic_init'):
            assert forbidden not in symbols, (smp, forbidden, symbols)
    # Compiling every app source must not pull lwIP into the WIFI=none image.
    mqtt_obj = Path(directory)/'mqtt.o'
    subprocess.run(base + ['-c', str(root/'app_program/mqtt_client.c'),
        '-o', str(mqtt_obj)], check=True)
    mqtt_symbols = subprocess.check_output(['nm', '-u', str(mqtt_obj)], text=True)
    assert not any(name in mqtt_symbols for name in ('tcp_', 'pbuf_', 'netif_')), mqtt_symbols
    conflict = subprocess.run(base + ['-DROBOT_BUDDY5_ULTRASONIC_TEST=1',
        '-fsyntax-only', str(root/'app_program/app_main.c')], capture_output=True, text=True)
    assert conflict.returncode != 0 and 'Select only one isolated subsystem test' in conflict.stderr
print('IMU+encoder test startup: SMP0/1 readout active, drive tasks isolated; conflicting test modes rejected.')
