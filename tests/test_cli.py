"""Tests for CLI interface."""
import pytest
import json
import tempfile
import os
from urdf_to_sva.cli import main


MINIMAL_URDF = """<?xml version="1.0"?>
<robot name="test_robot">
  <link name="world"/>
  <link name="link1"/>
  <joint name="joint1" type="revolute">
    <parent link="world"/>
    <child link="link1"/>
    <origin xyz="0 0 0.5" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14"/>
  </joint>
</robot>
"""


def test_cli_basic_conversion(tmp_path):
    # Create input file
    input_file = tmp_path / "test.urdf"
    input_file.write_text(MINIMAL_URDF)

    output_file = tmp_path / "output.json"

    # Run CLI
    exit_code = main([str(input_file), "-o", str(output_file)])

    assert exit_code == 0
    assert output_file.exists()

    # Verify output
    result = json.loads(output_file.read_text())
    assert result["name"] == "TEST_ROBOT"
    assert len(result["joints"]) == 1


def test_cli_stdout(tmp_path, capsys):
    input_file = tmp_path / "test.urdf"
    input_file.write_text(MINIMAL_URDF)

    exit_code = main([str(input_file)])

    assert exit_code == 0

    captured = capsys.readouterr()
    result = json.loads(captured.out)
    assert result["name"] == "TEST_ROBOT"


def test_cli_pretty_print(tmp_path):
    input_file = tmp_path / "test.urdf"
    input_file.write_text(MINIMAL_URDF)

    output_file = tmp_path / "output.json"

    exit_code = main([str(input_file), "-o", str(output_file), "--pretty"])

    assert exit_code == 0

    content = output_file.read_text()
    # Pretty print should have newlines and indentation
    assert "\n" in content
    assert "    " in content


def test_cli_missing_input():
    exit_code = main(["nonexistent.urdf"])
    assert exit_code == 1


def test_cli_invalid_urdf(tmp_path):
    input_file = tmp_path / "bad.urdf"
    input_file.write_text("<not-a-robot/>")

    exit_code = main([str(input_file)])
    assert exit_code == 1


def test_cli_no_strict_mode(tmp_path, capsys):
    # URDF with unknown joint type
    bad_urdf = """<?xml version="1.0"?>
    <robot name="test">
      <link name="base"/>
      <link name="link1"/>
      <joint name="j1" type="unknown">
        <parent link="base"/>
        <child link="link1"/>
      </joint>
    </robot>
    """
    input_file = tmp_path / "test.urdf"
    input_file.write_text(bad_urdf)

    # Should fail in strict mode (default)
    exit_code = main([str(input_file)])
    assert exit_code == 1

    # Should warn but succeed in lenient mode
    exit_code = main([str(input_file), "--no-strict"])
    # May still fail if no valid joints, but shouldn't raise
