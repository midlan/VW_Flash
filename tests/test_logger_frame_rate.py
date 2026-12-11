"""Logger frame rate: measured from the frames actually written, reported to the GUI."""

import os
import tempfile
import threading
import time
import unittest

from lib import simos_hsl
from lib.connections import usb_isotp_connection
from tests.test_dsg_hsl import FakeSerial, FakeTCU, fill_values, write_params


def make_config_dir(dsg=True):
    d = tempfile.mkdtemp()
    os.makedirs(os.path.join(d, "csv"))
    write_params(os.path.join(d, "csv"), "parameters_dsg_F49.csv")
    with open(os.path.join(d, "csv", "parameters_3e.csv"), "w") as f:
        f.write(
            "Name,Unit,Equation,Format,Address,Length,Signed,ProgMin,ProgMax,"
            "WarnMin,WarnMax,Smoothing,Enabled,Tabs,Assign To\n"
            "Engine Speed,rpm,x,%01.0f,0xd0012496,2,FALSE,0,7000,0,8000,0,TRUE,,rpm\n"
        )
    with open(os.path.join(d, "log_config.yaml"), "w") as f:
        f.write(
            'Log Prefix: "T"\nLog Trigger: "rpm > 100"\n'
            "Mode3E:\n    fps: 20\n    param_file: csv/parameters_3e.csv\n"
            + ("ModeDSG:\n    param_file: csv/parameters_dsg_F49.csv\n" if dsg else "")
        )
    return d


class TestFrameRate(unittest.TestCase):
    def test_rate_counts_written_frames(self):
        logger = simos_hsl.hsl_logger(
            mode="HSL", path=make_config_dir(dsg=False) + "/", interface="TEST"
        )
        logger.dataStreamBuffer = {}  # set by the poll before each frame
        start = logger.rateTime
        for _ in range(46):
            logger.writeCSV("0")
        self.assertEqual(logger.updateFrameRate(now=start + 0.5), 0.0)  # window open
        self.assertAlmostEqual(logger.updateFrameRate(now=start + 1.0), 46.0)
        for _ in range(10):
            logger.writeCSV("0")
        self.assertAlmostEqual(logger.updateFrameRate(now=start + 3.0), 5.0)

    def test_gui_callback_gets_frame_rate(self):
        d = make_config_dir()
        seen = []
        tcu = FakeTCU()
        fill_values(tcu)
        FakeSerial.tcu = tcu
        original = usb_isotp_connection.serial.Serial
        usb_isotp_connection.serial.Serial = FakeSerial
        try:
            logger = simos_hsl.hsl_logger(
                mode="HSL",
                path=d + "/",
                interface="USBISOTP_FAKE",
                singleCSV=True,
                callbackFunction=lambda **kw: seen.append(kw),
            )
            t = threading.Thread(target=logger.startLogger, daemon=True)
            t.start()
            time.sleep(2.0)
            logger.stop()
            t.join(5)
        finally:
            usb_isotp_connection.serial.Serial = original
        rates = [
            kw["frame_rate"]
            for kw in seen
            if kw.get("logger_status") == "Logger Running" and "frame_rate" in kw
        ]
        self.assertTrue(rates, seen[:3])
        self.assertGreater(max(rates), 5.0)  # fps capped at 20 in the config
        self.assertLessEqual(max(rates), 21.0)


if __name__ == "__main__":
    unittest.main()
