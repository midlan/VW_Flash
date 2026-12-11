"""Engine logger parameter file: rows with Enabled = FALSE are not polled."""

import os
import tempfile
import unittest

from lib import simos_hsl

HEADER = (
    "Name,Unit,Equation,Format,Address,Length,Signed,ProgMin,ProgMax,"
    "WarnMin,WarnMax,Smoothing,Enabled,Tabs,Assign To\n"
)


class TestEnabledColumn(unittest.TestCase):
    def test_disabled_rows_are_skipped(self):
        d = tempfile.mkdtemp()
        os.makedirs(os.path.join(d, "csv"))
        with open(os.path.join(d, "csv", "parameters_3e.csv"), "w") as f:
            f.write(
                HEADER
                + "Engine Speed,rpm,x,%01.0f,0xd0012496,2,FALSE,0,7000,0,8000,0,TRUE,,rpm\n"
                + "Wheel Speed FL,km/h,x/100,%01.1f,0xd0011111,2,FALSE,0,300,0,300,0,FALSE,,\n"
                + "Coolant Temp,C,x-40,%01.0f,0xd0012222,1,FALSE,-40,150,0,120,0,true,,\n"
            )
        with open(os.path.join(d, "log_config.yaml"), "w") as f:
            f.write(
                'Log Prefix: "T"\nLog Trigger: "rpm > 100"\n'
                "Mode3E:\n    fps: 50\n    param_file: csv/parameters_3e.csv\n"
            )
        logger = simos_hsl.hsl_logger(mode="HSL", path=d + "/", interface="TEST")
        names = [p["Name"] for p in logger.logParams.values()]
        self.assertEqual(names, ["Engine Speed", "Coolant Temp"])
        self.assertEqual(logger.csvHeader, "Time,Engine Speed,Coolant Temp")
        self.assertEqual(logger.assignments, {"rpm": 0})


if __name__ == "__main__":
    unittest.main()
