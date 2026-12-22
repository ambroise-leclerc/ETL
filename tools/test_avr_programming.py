#!/usr/bin/env python3
"""Checks the targets of cmake/AVRProgramming.cmake with the AVR toolchain, without any hardware."""
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def data(path):
    """Data bytes of an Intel HEX file, by address."""
    memory, base = {}, 0
    for line in path.read_text().split():
        record = bytes.fromhex(line[1:])
        length, address, kind = record[0], int.from_bytes(record[1:3], "big"), record[3]
        payload = record[4:4 + length]
        if kind == 0:
            memory.update({base + address + i: byte for i, byte in enumerate(payload)})
        elif kind in (2, 4):
            base = int.from_bytes(payload, "big") << (4 if kind == 2 else 16)
    return memory


class AVRProgrammingTargets(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix="etl-avr-programming-")
        self.addCleanup(temporary.cleanup)
        self.build = Path(temporary.name)

    def cmake(self, *arguments):
        return subprocess.run(["cmake", *arguments], capture_output=True, text=True)

    def configure(self, *extra, mcu="atmega328p"):
        result = self.cmake("-S", str(ROOT / "test/avr_programming"), "-B", str(self.build),
                            f"-DCMAKE_TOOLCHAIN_FILE={ROOT / 'cmake/avr-gcc-toolchain.cmake'}",
                            f"-DETL_AVR_MCU={mcu}", *extra)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def target(self, name):
        return self.cmake("--build", str(self.build), "--target", name)

    def images(self):
        result = self.target("firmware-production")
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        return {memory: data(self.build / f"firmware.{memory}.hex")
                for memory in ("flash", "eeprom", "fuse", "lock")}

    def test_one_image_per_memory(self):
        self.configure("-DWITH_DATA=ON")
        images = self.images()
        self.assertEqual(images["fuse"], {0: 0x62, 1: 0xD9, 2: 0xFF})
        self.assertEqual(images["lock"], {0: 0xFC})
        self.assertEqual(images["eeprom"], {0: 1, 1: 2, 2: 3, 3: 4})
        # Nothing but the program in flash
        self.assertTrue(images["flash"])
        self.assertLess(max(images["flash"]), 32 * 1024)

    def test_updi_parts(self):
        """Named fuses and lock values of examples/avr/fuses_<part>.cpp: one image per memory, and the part name."""
        for mcu, flash_size, fuses, lock in (
                ("attiny1616", 16 * 1024, [0x00, 0x00, 0x7E, 0x00, 0x00, 0xF7, 0xFF, 0x00, 0x00], [0xC5]),
                ("avr128da48", 128 * 1024, [0x00, 0x00, 0x00, 0x00, 0x00, 0xC1, 0x00, 0x00, 0x00],
                 [0x5C, 0xC5, 0xC5, 0x5C])):
            with self.subTest(mcu=mcu):
                temporary = tempfile.TemporaryDirectory(prefix="etl-avr-programming-")
                self.addCleanup(temporary.cleanup)
                self.build = Path(temporary.name)
                self.configure("-DETL_AVR_AVRDUDE=echo", "-DETL_AVR_PROGRAMMER=serialupdi", "-DETL_AVR_PORT=/dev/ttyUSB0",
                               mcu=mcu)
                images = self.images()
                self.assertEqual(images["fuse"], dict(enumerate(fuses)))
                self.assertEqual(images["lock"], dict(enumerate(lock)))
                self.assertEqual(images["eeprom"], {})
                self.assertTrue(images["flash"])
                self.assertLess(max(images["flash"]), flash_size)
                result = self.target("firmware-flash")
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                self.assertIn(f"-c serialupdi -p {mcu} -P /dev/ttyUSB0 -U flash:w:", result.stdout)

    def test_absent_memories_give_empty_images(self):
        self.configure()
        images = self.images()
        self.assertEqual((images["eeprom"], images["fuse"], images["lock"]), ({}, {}, {}))

    def test_flash_and_verify_need_a_programmer(self):
        self.configure()
        for action in ("flash", "verify"):
            result = self.target(f"firmware-{action}")
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("Set ETL_AVR_PROGRAMMER", result.stdout)

    def test_avrdude_command_line(self):
        # "echo" stands for avrdude and prints the arguments it receives
        self.configure("-DETL_AVR_AVRDUDE=echo", "-DETL_AVR_PROGRAMMER=usbasp", "-DETL_AVR_PORT=usb",
                       "-DETL_AVR_AVRDUDE_FLAGS=-B;4")
        for action, operation in (("flash", "w"), ("verify", "v")):
            result = self.target(f"firmware-{action}")
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertIn(f"-c usbasp -p atmega328p -P usb -B 4 -U flash:{operation}:", result.stdout)
            self.assertIn("firmware.flash.hex:i", result.stdout)

    def test_device_change_is_refused(self):
        self.configure()
        result = self.cmake(str(self.build), "-DETL_AVR_MCU=attiny84")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("compiles for atmega328p", " ".join(result.stderr.split()))

    def test_replacement_command(self):
        self.configure("-DETL_AVR_FLASH_COMMAND=echo;tool;@MCU@;@HEX@;@ELF@")
        result = self.target("firmware-flash")
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn(f"tool atmega328p {self.build / 'firmware.flash.hex'} {self.build / 'firmware'}",
                      result.stdout)


if __name__ == "__main__":
    unittest.main()
