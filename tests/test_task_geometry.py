import math

import pytest

from simulator_server.tasks.geometry import Footprint, overlap_ratio, rotated_overlap_ratio


@pytest.mark.parametrize("angle", [0.0, math.pi / 2, math.pi, -math.pi / 2])
def test_matching_oriented_rectangles_have_full_overlap(angle):
    rectangle = Footprint((0.55, 0.05), (0.12, 0.04))
    assert rotated_overlap_ratio(rectangle, rectangle, angle, angle) == pytest.approx(1.0)


@pytest.mark.parametrize("angle", [math.pi / 2, -math.pi / 2])
def test_rotating_long_bar_changes_its_footprint(angle):
    rectangle = Footprint((0.55, 0.05), (0.12, 0.04))
    # Intersection is 4 x 4 cm; the subject is 12 x 4 cm.
    assert rotated_overlap_ratio(rectangle, rectangle, angle) == pytest.approx(1 / 3)


@pytest.mark.parametrize("angle", [math.pi / 4, -math.pi / 4])
def test_rotated_square_intersection_matches_analytic_area(angle):
    square = Footprint((0.0, 0.0), (2.0, 2.0))
    assert rotated_overlap_ratio(square, square, angle) == pytest.approx(2 * math.sqrt(2) - 2)


@pytest.mark.parametrize("center", [(0, 0), (0.35, 0), (0.9, 0.6), (1, 0), (2, 0)])
def test_unrotated_intersection_matches_axis_aligned_formula(center):
    subject = Footprint(center, (1.0, 1.0))
    target = Footprint((0.0, 0.0), (1.0, 1.0))
    assert rotated_overlap_ratio(subject, target, 0.0) == pytest.approx(
        overlap_ratio(subject, target)
    )


def test_coverage_is_relative_to_subject_not_target_or_union():
    small = Footprint((0.0, 0.0), (1.0, 1.0))
    large = Footprint((0.0, 0.0), (4.0, 4.0))
    assert rotated_overlap_ratio(small, large, math.pi / 4) == pytest.approx(1.0)
    assert rotated_overlap_ratio(large, small, math.pi / 4) == pytest.approx(1 / 16)


@pytest.mark.parametrize("size", [(0.0, 1.0), (1.0, 0.0)])
def test_degenerate_footprints_have_zero_overlap(size):
    empty = Footprint((0.0, 0.0), size)
    rectangle = Footprint((0.0, 0.0), (1.0, 1.0))
    assert rotated_overlap_ratio(empty, rectangle, 0.3) == 0.0
    assert rotated_overlap_ratio(rectangle, empty, 0.3) == 0.0


def test_overlap_is_invariant_to_shared_rotation_and_translation():
    subject = Footprint((0.02, 0.01), (0.12, 0.04))
    target = Footprint((0.0, 0.0), (0.12, 0.04))
    expected = rotated_overlap_ratio(subject, target, 0.3, -0.1)
    angle = 1.2

    def transform(rectangle):
        x, y = rectangle.center
        return Footprint(
            (math.cos(angle) * x - math.sin(angle) * y + 0.55,
             math.sin(angle) * x + math.cos(angle) * y - 0.15),
            rectangle.size,
        )

    assert rotated_overlap_ratio(
        transform(subject), transform(target), 0.3 + angle, -0.1 + angle,
    ) == pytest.approx(expected)
