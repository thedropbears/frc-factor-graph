import frc_factor_graph

import robotpy_fields
import wpimath


def test_initialisation():
    field = robotpy_fields.get_field(robotpy_fields.FieldId.FRC_2026_REBUILT_WELDED)
    modules = [
        wpimath.Translation2d(1, 1),
        wpimath.Translation2d(-1, 1),
        wpimath.Translation2d(-1, -1),
        wpimath.Translation2d(1, -1),
    ]
    estimator = frc_factor_graph.SwerveDrivePoseEstimator(modules, field)
