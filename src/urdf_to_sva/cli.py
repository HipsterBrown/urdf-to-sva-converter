"""Command-line interface for URDF to SVA converter."""
import argparse
import json
import sys
from pathlib import Path

from urdf_to_sva.parser import parse_urdf, URDFParseError
from urdf_to_sva.converter import convert_urdf_to_sva


def main(argv: list[str] = None) -> int:
    """Main entry point for CLI.

    Args:
        argv: Command line arguments (defaults to sys.argv[1:])

    Returns:
        Exit code (0 for success, 1 for error)
    """
    parser = argparse.ArgumentParser(
        description="Convert URDF kinematics files to SVA JSON format"
    )
    parser.add_argument(
        "input",
        help="Input URDF file path"
    )
    parser.add_argument(
        "-o", "--output",
        help="Output JSON file path (default: stdout)"
    )
    parser.add_argument(
        "--no-strict",
        action="store_true",
        help="Warn instead of fail on non-critical errors"
    )
    parser.add_argument(
        "--pretty",
        action="store_true",
        help="Pretty-print JSON output with indentation"
    )

    args = parser.parse_args(argv)

    # Read input file
    input_path = Path(args.input)
    if not input_path.exists():
        print(f"Error: Input file not found: {args.input}", file=sys.stderr)
        return 1

    try:
        urdf_content = input_path.read_text()
    except Exception as e:
        print(f"Error reading file: {e}", file=sys.stderr)
        return 1

    # Parse URDF
    strict = not args.no_strict
    try:
        robot = parse_urdf(urdf_content, strict=strict)
    except URDFParseError as e:
        print(f"Error: {e}", file=sys.stderr)
        return 1

    # Convert to SVA
    try:
        sva_data = convert_urdf_to_sva(robot)
    except Exception as e:
        print(f"Error during conversion: {e}", file=sys.stderr)
        return 1

    # Output JSON
    indent = 4 if args.pretty else None
    json_output = json.dumps(sva_data, indent=indent)

    if args.output:
        output_path = Path(args.output)
        try:
            output_path.write_text(json_output)
        except Exception as e:
            print(f"Error writing output: {e}", file=sys.stderr)
            return 1
    else:
        print(json_output)

    return 0


if __name__ == "__main__":
    sys.exit(main())
