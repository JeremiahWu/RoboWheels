"""RDK X5 AT8236 hardware PWM. Idle pins are driven low in GPIO mode."""
from pathlib import Path

class MotorPWM:
    PINS = {29: ('34140000.pwm', 0),
            31: ('34140000.pwm', 1), 32: ('34170000.pwm', 0),
            33: ('34170000.pwm', 1)}

    GPIO = {
        29: ('34120000.gpio', 20, 'lsio_gpio0_20', 'pinctrl_pwm0_0'),
        31: ('34120000.gpio', 21, 'lsio_gpio0_21', 'pinctrl_pwm0_1'),
        32: ('34130000.gpio', 9, 'lsio_gpio1_9', 'pinctrl_pwm3_0'),
        33: ('34130000.gpio', 10, 'lsio_gpio1_10', 'pinctrl_pwm3_1'),
    }
    MUX = Path('/sys/kernel/debug/pinctrl/34180000.lsio_iomuxc/pinmux-select')

    @classmethod
    def hold_low(cls, pin):
        label, offset, gpio_group, _ = cls.GPIO[pin]
        root = Path('/sys/class/gpio')
        chips = [chip for chip in root.glob('gpiochip*')
                 if (chip / 'label').read_text().strip() == label]
        if len(chips) != 1:
            raise RuntimeError(f'Cannot locate GPIO controller for BOARD {pin}')
        number = int((chips[0] / 'base').read_text()) + offset
        line = root / f'gpio{number}'
        if not line.exists():
            (root / 'export').write_text(str(number))
        (line / 'direction').write_text('low')
        cls.MUX.write_text(f'{gpio_group} lsio_iomuxc\n')

    def __init__(self, pins, frequency=200):
        if frequency <= 0:
            raise ValueError('PWM frequency must be positive')
        self.paths = {}; self.values = {}
        period = round(1e9 / frequency)
        self.period = period
        pins = tuple(pins)
        for pin in pins:
            self.hold_low(pin)
        try:
            for pin in pins:
                device, channel = self.PINS[pin]
                chips = [p for p in Path('/sys/class/pwm').glob('pwmchip*')
                         if (p / 'device').resolve().name == device]
                if len(chips) != 1:
                    raise RuntimeError('Cannot locate PWM controller for BOARD %s' % pin)
                chip = chips[0]; target = chip / ('pwm%d' % channel)
                if not target.exists(): (chip / 'export').write_text(str(channel))
                if int((target / 'period').read_text()) == 0:
                    (target / 'period').write_text(str(period))
                (target / 'enable').write_text('0')
                (target / 'duty_cycle').write_text('0')
                self.paths[pin] = target
                (target / 'period').write_text(str(period))
                (target / 'polarity').write_text('normal')
                self.values[pin] = 0
        except BaseException:
            self.stop()
            raise

    def set(self, pin, percent):
        if not 0 <= percent <= 100: raise ValueError('Duty outside 0..100')
        if self.values.get(pin) == percent: return
        p = self.paths[pin]
        if percent == 0:
            self.hold_low(pin)
            (p / 'enable').write_text('0')
            (p / 'duty_cycle').write_text('0')
        else:
            (p / 'duty_cycle').write_text(str(round(self.period * percent / 100)))
            (p / 'enable').write_text('1')
            if self.values.get(pin) == 0:
                self.MUX.write_text(f'{self.GPIO[pin][3]} lsio_iomuxc\n')
        self.values[pin] = percent

    def drive(self, in1, in2, signed_duty, forward_input=2):
        if signed_duty == 0:
            self.set(in1, 0); self.set(in2, 0); return
        active = in2 if forward_input == 2 else in1
        if signed_duty < 0: active = in1 if active == in2 else in2
        inactive = in2 if active == in1 else in1
        self.set(inactive, 0)
        self.set(active, abs(signed_duty))

    def stop(self):
        errors = []
        for pin, p in self.paths.items():
            try:
                self.hold_low(pin)
                (p / 'enable').write_text('0')
                (p / 'duty_cycle').write_text('0')
                self.values[pin] = 0
            except (OSError, RuntimeError) as exc:
                errors.append(f'BOARD {pin}: {exc}')
        if errors: raise RuntimeError('PWM stop failures: ' + '; '.join(errors))


if __name__ == '__main__':
    # Boot preset only. Do not invoke while a motor controller is running.
    for board_pin in MotorPWM.PINS:
        MotorPWM.hold_low(board_pin)
        print(f'BOARD {board_pin}: GPIO output LOW')
