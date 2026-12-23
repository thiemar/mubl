"""UART updates on the synthetic GD32E230x6 flash and SRAM layout."""
import struct
import unittest

from clients import EOC, FAILED, INVALID, OK, SET_BAUD, SerialClient
from sim import LINK_SERIAL, Sim, STATE_APP, STATE_BOOTLOADER, make_image


class GD32E230(unittest.TestCase):
    def setUp(self):
        self.sim = Sim(geometry=4)
        self.sim.boot()
        self.client = SerialClient(self.sim)

    def test_layout_and_full_size_image(self):
        sim = self.sim
        self.assertEqual((sim.app_base, sim.app_size, sim.granule), (0x08001C00, 25 * 1024, 4))
        self.assertEqual(sim.handoff_addr, 0x20000000)
        image = make_image(sim, size=sim.app_size, sp=0x20001800)
        info, status = self.client.upload(image)
        self.assertEqual((info['board_id'], info['fw_size'], status), (sim.board_id, len(image), OK))
        self.assertEqual(sim.run(50), STATE_APP)
        self.assertEqual(sim.flash(0, len(image)), image)
        self.assertEqual(sim.errors(), 0)

    def test_interrupted_update_recovers(self):
        sim = self.sim
        info = self.client.identify()
        self.assertEqual(self.client.erase(), OK)
        image = make_image(sim, size=2100, sp=0x20001800)
        self.assertEqual(self.client.program(image[:252]), OK)
        self.assertEqual(sim.flash(0, 8), b'\xff' * 8)
        self.assertEqual(sim.boot(), STATE_BOOTLOADER)
        self.assertEqual(sim.run(1500), STATE_BOOTLOADER)
        self.assertEqual(self.client.upload(image), (info, OK))
        self.assertEqual(sim.run(50), STATE_APP)

    def test_wrong_board_stays_in_bootloader(self):
        image = make_image(self.sim, board_id=self.sim.board_id + 1, sp=0x20001800)
        self.assertEqual(self.client.upload(image)[1], FAILED)
        self.assertEqual(self.sim.flash(0, 4), b'\xff' * 4)
        self.assertEqual(self.sim.run(1500), STATE_BOOTLOADER)

    def test_unsupported_baud_leaves_uart_reachable(self):
        self.client.identify()
        for baud in (460800, 2000000):           # the main loop at 8 MHz keeps up with 230400
            result = self.client.command(bytes([SET_BAUD]) + struct.pack('<I', baud) + bytes([EOC]))
            self.assertEqual(result[1], INVALID)
            self.assertEqual(self.client.sync(), OK)
        self.sim.write_handoff(link=LINK_SERIAL, baud=2000000)
        self.sim.boot(keep_ram=True)
        self.assertEqual(self.client.sync(), OK)
