"""Exercise real launch parameter typing when a ROS 2 environment is sourced."""

import importlib.util
from pathlib import Path
import unittest
from unittest.mock import patch

try:
    from launch import LaunchContext
    from launch_ros.parameter_descriptions import ParameterValue
except ImportError:
    HAVE_LAUNCH = False
else:
    HAVE_LAUNCH = True


@unittest.skipUnless(HAVE_LAUNCH, "ROS 2 launch/launch_ros are unavailable")
class LaunchParameterTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        launch_path = Path(__file__).resolve().parents[1] / "launch" / "tracking.launch.py"
        spec = importlib.util.spec_from_file_location("mera_tracking_launch_test", launch_path)
        cls.launch_file = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.launch_file)

    def _parameters(self, **values):
        context = LaunchContext()
        context.launch_configurations.update({
            "config_file": "custom_parameters.yaml", "use_sim_time": "true",
            "use_stamped_cmd_vel": "", "output_dir": "", "output_csv": "",
            "trajectory": "", "duration_s": "",
        })
        context.launch_configurations.update(values)
        # Only prevent launching a process. The substitutions and parameter
        # construction/evaluation below use the installed ROS implementation.
        with patch.object(self.launch_file, "Node") as node_factory:
            self.launch_file._launch_tracker(context)
        parameters = node_factory.call_args.kwargs["parameters"]
        self.assertEqual(parameters[0], "custom_parameters.yaml")
        for parameter in parameters[1].values():
            self.assertIsInstance(parameter, ParameterValue)
        return {name: value.evaluate(context) for name, value in parameters[1].items()}

    def test_boolean_overrides_are_evaluated_as_boolean(self):
        for text, expected in (("true", True), ("false", False)):
            with self.subTest(text=text):
                result = self._parameters(use_sim_time=text, use_stamped_cmd_vel=text)
                self.assertIs(result["use_sim_time"], expected)
                self.assertIs(result["use_stamped_cmd_vel"], expected)

    def test_duration_is_float_and_string_overrides_stay_strings(self):
        result = self._parameters(duration_s="12.5", output_dir="true", output_csv="3.14")
        self.assertIs(type(result["duration_s"]), float)
        self.assertEqual(result["duration_s"], 12.5)
        self.assertEqual(result["output_dir"], "true")
        self.assertEqual(result["output_csv"], "3.14")

    def test_empty_optional_overrides_preserve_parameter_file(self):
        self.assertEqual(self._parameters(), {"use_sim_time": True})


if __name__ == "__main__":
    unittest.main()
