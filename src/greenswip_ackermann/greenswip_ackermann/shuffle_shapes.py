"""
shuffle_shapes.py
-----------------

Small helper used by the launch file to randomise the four objects in
`shapes.sdf` before Gazebo starts.

Important behaviour:
- The shape models themselves are not edited.
- Their height, roll, pitch and yaw are preserved from the original SDF.
- Only x and y are changed.
- Each object is placed on one of the fixed ground-plane slots requested for
  the assignment.

This keeps every launch visually different while still keeping the objects in
known valid testing positions.
"""

import argparse
import random
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Iterable, List, Sequence, Tuple


# These names must match the <model name="..."> entries inside worlds/shapes.sdf.
SHAPE_MODELS: Sequence[str] = (
    'target_box',
    'decoy_sphere',
    'decoy_capsule',
    'decoy_cylinder',
)

# Fixed valid ground-plane positions for the four shapes.
# The shuffle changes which model gets which slot; it does not move anything
# outside these coordinates.
GROUND_SLOTS: Sequence[Tuple[float, float]] = (
    (3.0, 0.7),
    (3.0, 0.0),
    (3.0, -0.7),
    (3.0, -1.5),
)


def _parse_pose(text: str) -> List[float]:
    """Convert an SDF pose string into [x, y, z, roll, pitch, yaw]."""
    values = [float(v) for v in text.split()]

    # SDF poses normally contain six values, but this keeps the script safe if
    # a shorter pose is ever written manually.
    while len(values) < 6:
        values.append(0.0)

    return values[:6]


def _format_pose(values: Sequence[float]) -> str:
    """Write pose values in a clean and readable SDF-friendly format."""
    return ' '.join(f'{v:.3f}' for v in values)


def _normalise_slots(slots: Iterable[Tuple[float, float]]) -> List[Tuple[float, float]]:
    """Validate and copy the list of allowed x/y slots."""
    clean_slots = [(float(x), float(y)) for x, y in slots]

    if len(clean_slots) < len(SHAPE_MODELS):
        raise ValueError(
            f'Need at least {len(SHAPE_MODELS)} slots, got {len(clean_slots)}'
        )

    return clean_slots


def create_shuffled_world(input_world, output_world, seed=None, slots=None):
    """Create a shuffled copy of an SDF world.

    Args:
        input_world: Path to the original SDF world.
        output_world: Path where the shuffled SDF should be written.
        seed: Optional random seed for repeatable placement.
        slots: Optional custom list of (x, y) positions. Defaults to
            GROUND_SLOTS.

    Returns:
        The output world path as a string.
    """
    input_world = Path(input_world)
    output_world = Path(output_world)
    valid_slots = _normalise_slots(GROUND_SLOTS if slots is None else slots)

    # Use a local random generator so this helper does not affect any other
    # random logic running in the same Python process.
    rng = random.Random(seed)
    shuffled_slots = valid_slots[:]
    rng.shuffle(shuffled_slots)

    # One unique slot is assigned to each shape model.
    slot_by_model = dict(zip(SHAPE_MODELS, shuffled_slots))

    tree = ET.parse(str(input_world))
    root = tree.getroot()
    found_models = set()

    for model in root.findall('.//model'):
        name = model.attrib.get('name', '')

        if name not in SHAPE_MODELS:
            continue

        pose = model.find('pose')
        if pose is None:
            pose = ET.SubElement(model, 'pose')
            pose.text = '0 0 0 0 0 0'

        pose_values = _parse_pose(pose.text or '0 0 0 0 0 0')
        x_pos, y_pos = slot_by_model[name]

        # Preserve z, roll, pitch and yaw so the cube stays a cube, the sphere
        # stays a sphere, etc. Only the ground-plane location changes.
        pose_values[0] = x_pos
        pose_values[1] = y_pos

        pose.text = _format_pose(pose_values)
        found_models.add(name)

    missing = sorted(set(SHAPE_MODELS) - found_models)
    if missing:
        raise RuntimeError(f'Missing models in world file: {missing}')

    output_world.parent.mkdir(parents=True, exist_ok=True)
    tree.write(str(output_world), encoding='utf-8', xml_declaration=True)

    return str(output_world)


def main():
    parser = argparse.ArgumentParser(
        description='Create a shuffled SDF world using fixed ground-plane slots.'
    )
    parser.add_argument('--input', required=True, help='Input SDF world path')
    parser.add_argument('--output', required=True, help='Output SDF world path')
    parser.add_argument('--seed', type=int, default=None, help='Optional repeatable seed')
    args = parser.parse_args()

    path = create_shuffled_world(
        input_world=args.input,
        output_world=args.output,
        seed=args.seed,
    )

    print(path)


if __name__ == '__main__':
    main()
