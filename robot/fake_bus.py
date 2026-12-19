"""Simulated PCA9685 register map for tests and --dry-run. Touches no hardware."""
from servo_driver import ALL_LED_OFF_H, FULL_OFF, LED0_ON_L


class FakeBus:
    def __init__(self, fail_after=None):
        self.registers = {}
        self.writes = []
        self.fail_after = fail_after

    def _count(self):
        if self.fail_after is not None and len(self.writes) >= self.fail_after:
            raise OSError("simulated I2C failure")

    def write_byte_data(self, address, register, value):
        self._count()
        self.writes.append((register, value))
        self.registers[register] = value
        if register == ALL_LED_OFF_H:
            for channel in range(16):
                self.registers[LED0_ON_L + 4 * channel + 3] = FULL_OFF

    def write_i2c_block_data(self, address, register, values):
        self._count()
        self.writes.append((register, list(values)))
        for offset, value in enumerate(values):
            self.registers[register + offset] = value

    def read_byte_data(self, address, register):
        return self.registers.get(register, 0)

    def off_counts(self, channel):
        base = LED0_ON_L + 4 * channel
        return self.registers.get(base + 2, 0) | self.registers.get(base + 3, 0) << 8

    def close(self):
        pass
