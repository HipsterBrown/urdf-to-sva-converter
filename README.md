# URDF to SVA Converter

A Python tool for converting URDF (Unified Robot Description Format) kinematics files to SVA (Spatial Vector Algebra) JSON format.

## Features

- **URDF XML Parsing**: Robust parsing of URDF robot descriptions with validation
- **Fixed Joint Collapsing**: Automatically collapses consecutive fixed joints by accumulating transforms
- **Coordinate Transformations**: Handles rotation representations (RPY, Euler angles, quaternions, rotation matrices)
- **Unit Conversions**: Converts meters to millimeters and radians to degrees
- **Mesh Geometry Handling**: Automatically provides default box geometry for links with mesh-based collision
- **Command-Line Interface**: Simple CLI for batch conversions
- **Flexible Error Handling**: Strict mode for validation or non-strict mode for permissive parsing

## Installation

```bash
pip install -e .
```

For development with testing support:

```bash
pip install -e ".[dev]"
```

## Usage

### Command Line

Convert a URDF file to SVA JSON format:

```bash
# Output to stdout
urdf-to-sva robot.urdf

# Save to file
urdf-to-sva robot.urdf -o output.json

# Pretty-print JSON
urdf-to-sva robot.urdf --pretty

# Non-strict mode (warnings instead of errors)
urdf-to-sva robot.urdf --no-strict
```

### Python API

```python
from urdf_to_sva.parser import parse_urdf
from urdf_to_sva.converter import convert_urdf_to_sva

# Read and parse URDF
with open("robot.urdf") as f:
    urdf_content = f.read()

robot = parse_urdf(urdf_content)

# Convert to SVA format
sva_data = convert_urdf_to_sva(robot)

# sva_data is a dictionary ready for JSON serialization
import json
print(json.dumps(sva_data, indent=2))
```

## Example

Given a URDF file like `ur20.urdf`:

```xml
<?xml version="1.0" ?>
<robot name="ur20">
  <link name="world"/>
  <link name="base_link"/>

  <joint name="base_joint" type="fixed">
    <parent link="world"/>
    <child link="base_link"/>
    <origin xyz="0 0 0.2363" rpy="0 0 0"/>
  </joint>

  <joint name="shoulder_pan_joint" type="revolute">
    <parent link="base_link"/>
    <child link="shoulder_link"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-6.28" upper="6.28"/>
  </joint>

  <link name="shoulder_link">
    <collision>
      <geometry>
        <box size="0.1225 0.1225 0.333"/>
      </geometry>
    </collision>
  </link>
</robot>
```

Running:

```bash
urdf-to-sva ur20.urdf --pretty
```

Produces SVA JSON with:
- Fixed joints collapsed (base_joint merged into base_link transform)
- Units converted (0.2363m → 236.3mm)
- Rotation limits in degrees
- Geometry information preserved

```json
{
  "name": "UR20",
  "kinematic_param_type": "SVA",
  "links": [
    {
      "id": "base_link",
      "parent": "world",
      "translation": {
        "x": 0,
        "y": 0,
        "z": 236.3
      }
    },
    {
      "id": "shoulder_link",
      "parent": "shoulder_pan_joint",
      "geometry": {
        "type": "box",
        "x": 122.5,
        "y": 122.5,
        "z": 333
      }
    }
  ],
  "joints": [
    {
      "id": "shoulder_pan_joint",
      "type": "revolute",
      "parent": "base_link",
      "axis": {
        "x": 0,
        "y": 0,
        "z": 1
      },
      "min": -359.8,
      "max": 359.8
    }
  ]
}
```

## Supported Joint Types

- `revolute` - Rotational joints with limits (converted to degrees)
- `continuous` - Rotational joints without limits
- `prismatic` - Linear joints with limits (converted to millimeters)
- `fixed` - Fixed transforms (collapsed into parent link)

## Geometry Handling

The converter supports multiple collision geometry types:

- **Box geometry**: Explicitly defined box dimensions are preserved and converted to millimeters
- **Sphere geometry**: Supported (future implementation)
- **Capsule geometry**: Supported (future implementation)
- **Mesh geometry**: When a link uses mesh-based collision geometry (e.g., `.stl`, `.dae` files), the converter automatically generates a default box geometry:
  - Dimensions: 100mm × 100mm × 100mm cube
  - Translation: None (origin-aligned)
  - Orientation: `ov_degrees` type with `x=0`, `y=0`, `z=1`, `th=0`

This ensures that all links have appropriate collision representations in the SVA format, even when the original URDF uses mesh files that may not be available during conversion.

## Unit Conversions

The converter performs automatic unit conversions:

| URDF | SVA | Applied To |
|------|-----|------------|
| meters | millimeters | Translations, prismatic joint limits, geometry sizes |
| radians | degrees | Revolute/continuous joint limits |

## Testing

Run the test suite:

```bash
# All tests
pytest

# Specific test file
pytest tests/test_converter.py

# With verbose output
pytest -v

# Specific test
pytest tests/test_converter.py::test_convert_simple_chain
```

## How It Works

### Fixed Joint Collapsing

The converter intelligently collapses consecutive fixed joints by accumulating their transforms:

1. Traverse the kinematic tree from root links
2. For fixed joints, accumulate translation and rotation transforms
3. When a movable joint is encountered, emit the accumulated transform on the parent link
4. Continue processing the child chain

This reduces redundant links in the output while preserving the correct kinematic structure.

### Transform Composition

Transforms are composed using homogeneous transformation matrices:
- Rotations are multiplied: `R_combined = R1 @ R2`
- Translations are composed: `t_combined = t1 + R1 @ t2`

This ensures correct accumulation of transforms through the kinematic chain.

### Mesh Geometry Handling

When a URDF link specifies mesh-based collision geometry (using `<mesh>` elements), the converter:

1. Detects the mesh geometry during parsing
2. Flags the link as having mesh-based collision
3. During conversion, replaces the mesh with a default 100mm cube
4. Applies a standard `ov_degrees` orientation for consistency

This approach allows the converter to work with URDF files that reference external mesh files without requiring those files to be present. The default geometry serves as a placeholder that can be refined later based on the actual mesh dimensions.

## Project Structure

```
src/urdf_to_sva/
├── parser.py       # URDF XML parsing
├── converter.py    # Conversion logic and kinematic chain processing
├── transform.py    # Coordinate transformations and unit conversions
├── models.py       # Data classes for URDF and SVA representations
└── cli.py          # Command-line interface

tests/
├── test_parser.py      # Parser tests
├── test_converter.py   # Conversion logic tests
├── test_transform.py   # Transformation tests
└── test_integration.py # End-to-end tests
```

## License

[Your license here]

## Contributing

Contributions are welcome! Please ensure:
- All tests pass (`pytest`)
- New features include tests
- Code follows existing style conventions
