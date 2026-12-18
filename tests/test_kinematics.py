"""Offline joint-chain tests. All geometry is synthetic, in metres and radians."""
import io
import math
import sys
import unittest
from unittest.mock import patch

from bridge.kinematics import ArmKinematics, CartesianPath, IKPlanRejected

try:
    import numpy as np
except ImportError:
    np = None


AXES = ("y", "x", "z", "y", "z", "y", "x")
LENGTHS = (0, 0, .16, .22, .13, .19, 0)
START = [.3, .2, -.1, -1.35, .15, -.1, .4]


def fixture():
    links = ['<link name="base_link"/>']

    def add(name, parent, child, xyz, axis=None, rpy="0 0 0"):
        unit = {"x": "1 0 0", "y": "0 1 0", "z": "0 0 1"}
        kind = "revolute" if axis else "fixed"
        spec = (f'<axis xyz="{unit[axis]}"/><limit lower="-2.7" upper="2.8"/>'
                if axis else "")
        links.append(f'<link name="{child}"/><joint name="{name}" type="{kind}">'
                     f'<parent link="{parent}"/><child link="{child}"/>'
                     f'<origin xyz="{xyz}" rpy="{rpy}"/>{spec}</joint>')
        return child

    parent = "base_link"
    for i in range(1, 5):
        parent = add(f"torso_joint{i}", parent, f"torso_link{i}", "0 0 .11", "z", "0 .1 .3")
    for side, sign in (("left", 1), ("right", -1)):
        parent = add(side + "_base", "torso_link4", side + "_base_link",
                     f".1 {sign * .15} .12", rpy=f".07 -.15 {sign * .35}")
        for i, (axis, length) in enumerate(zip(AXES, LENGTHS), 1):
            parent = add(f"{side}_arm_joint{i}", parent, f"{side}_link{i}",
                         f"0 0 {-length}", axis)
        add(side + "_tool", parent, side + "_gripper_link", "0 0 -.09", rpy=".2 -.3 .15")
    return "<robot name='test'>" + "".join(links) + "</robot>"


def load(xml):
    hardware = io.BytesIO(b'{"R1-PRO":{"ECU":"E3"}}')
    with patch("pathlib.Path.open", side_effect=[hardware, io.BytesIO(xml.encode())]):
        return ArmKinematics()


def rotate(axis, angle):
    c, s = math.cos(angle), math.sin(angle)
    result = np.eye(3)
    i, j = {"x": (1, 2), "y": (2, 0), "z": (0, 1)}[axis]
    result[i, i] = result[j, j] = c
    result[i, j], result[j, i] = -s, s
    return result


def forward(side, q):
    """Independent FK for this fixture, including the rotated shoulder and tool."""
    sign = 1 if side == "left" else -1
    p = np.array([.1, sign * .15, .12])
    r = rotate("z", sign * .35) @ rotate("y", -.15) @ rotate("x", .07)
    for axis, length, angle in zip(AXES, LENGTHS, q):
        p -= length * r[:, 2]
        r = r @ rotate(axis, angle)
    return p - .09 * r[:, 2], r @ rotate("z", .15) @ rotate("y", -.3) @ rotate("x", .2)


class ModelTests(unittest.TestCase):
    def test_absent_model_disables_only_ik(self):
        with patch("pathlib.Path.open", side_effect=FileNotFoundError):
            solver = ArmKinematics()
        self.assertTrue(solver.reason)
        self.assertEqual(solver.limits, {})
        with self.assertRaises(ValueError) as caught:
            solver.solve("left", START, "x", 1)
        self.assertIs(type(caught.exception), ValueError)
        with self.assertRaises(ValueError):
            solver.tip_position("left", START, [0.] * 4)

    def test_limits_survive_missing_numpy(self):
        with patch.dict(sys.modules, {"numpy": None}):
            solver = load(fixture())
        self.assertTrue(solver.reason)
        self.assertEqual(solver.limits["right"], [[-2.7, 2.8]] * 7)
        self.assertEqual(solver.limits["torso"], [[-2.7, 2.8]] * 4)
        with self.assertRaises(ValueError) as caught:
            solver.solve("right", START, "x", 2)
        self.assertIs(type(caught.exception), ValueError)

    def test_corrupt_model_is_not_used(self):
        xml = fixture()
        for bad in (
            "<robot>", "<!DOCTYPE robot>" + xml, xml + " " * 300000,
            xml.replace("left_arm_joint4", "left_arm_joint3"),
            xml.replace('parent link="left_link3"', 'parent link="left_link5"'),
            xml.replace("right_gripper_link", "unknown_link"),
            xml.replace('<axis xyz="0 1 0"/>', '<axis xyz="0 1 0"/><axis xyz="1 0 0"/>'),
            xml.replace('lower="-2.7"', 'lower="nan"'),
            xml.replace('upper="2.8"', 'upper="-3"'),
            xml.replace('axis xyz="0 1 0"', 'axis xyz="0 0 0"'),
            xml.replace('rpy=".2 -.3 .15"', 'rpy="0 0 inf"'),
        ):
            solver = load(bad)
            self.assertTrue(solver.reason)
            self.assertEqual(solver.limits, {})


@unittest.skipIf(np is None, "IK requires NumPy")
class SolveTests(unittest.TestCase):
    def setUp(self):
        self.solver = load(fixture())
        self.assertEqual(self.solver.reason, "")

    def test_cached_chain_signed_steps_in_torso_frame(self):
        for side in ("left", "right"):
            p, r = forward(side, START)
            for index, axis in enumerate("xyz"):
                for mm in (-21, -20, -1, 1, 9, 20, 21):
                    with self.subTest(side=side, axis=axis, mm=mm):
                        q = self.solver.solve(side, START.copy(), axis, mm)
                        self.assertIsInstance(q, list)
                        self.assertEqual(len(q), 7)
                        self.assertTrue(all(lo <= v <= hi for v,(lo,hi) in zip(q,self.solver.limits[side])))
                        end_p, end_r = forward(side, q)
                        np.testing.assert_allclose(end_p - p, np.eye(3)[index] * mm / 1000, atol=2e-5)
                        np.testing.assert_allclose(end_r, r, atol=5e-5)

    def test_reachable_200_mm_endpoints_use_the_full_signed_displacement(self):
        torso = [0.] * 4
        origin = self.solver.tip_position("left", START, torso)
        for axis, mm, delta in [("x", 200, [.2, 0., 0.]), ("y", -200, [0., -.2, 0.])]:
            with self.subTest(axis=axis, mm=mm):
                q = self.solver.solve("left", START, axis, mm, torso)
                tip = self.solver.tip_position("left", q, torso)
                np.testing.assert_allclose(np.subtract(tip, origin), delta, atol=2e-5)
                np.testing.assert_allclose(forward("left", q)[1], forward("left", START)[1], atol=5e-5)

    def test_cartesian_path_keeps_attitude_and_preserves_each_holding_reference(self):
        torso = [.12, .27, -.38, .51]
        reference = START.copy()
        reference[3] += .0026
        for side in ("left", "right"):
            q0 = self.solver.tip_position(side, START, torso)
            _, orientation = forward(side, START)
            for index, axis in enumerate("xyz"):
                for mm in (-15, 5, 15):
                    with self.subTest(side=side, axis=axis, mm=mm):
                        path = self.solver.plan(side, START, axis, mm, torso, reference, self.solver.limits[side])
                        self.assertEqual(path.command(0), reference)
                        for t in np.linspace(0., 1., 31):
                            q = path.measured(float(t))
                            tip = self.solver.tip_position(side, q, torso)
                            np.testing.assert_allclose(np.subtract(tip, q0), np.eye(3)[index]*t*mm/1000,
                                                       atol=5e-5, rtol=0)
                            np.testing.assert_allclose(forward(side, q)[1], orientation, atol=2e-4, rtol=0)
                            np.testing.assert_allclose(np.subtract(path.command(float(t)), q),
                                                       np.subtract(reference, START), atol=1e-12)

    def test_plan_refuses_large_reference_gap_and_clipped_command(self):
        bounds = [pair.copy() for pair in self.solver.limits["left"]]
        for reason in ("difference", "cap"):
            ref = START.copy()
            ref[0] += .01 if reason == "difference" else .002
            if reason == "cap":
                bounds[0][1] = START[0] + .0015
            with self.subTest(reason=reason), self.assertRaises(IKPlanRejected):
                self.solver.plan("left", START, "z", 5, [0.]*4, ref, bounds)

    def test_long_downward_plan_tracks_the_line_and_preserves_holding_bias(self):
        torso = [0.] * 4
        reference = START.copy()
        reference[3] += .0026
        path = self.solver.plan("left", START, "z", -100, torso, reference, self.solver.limits["left"])
        self.assertEqual(path.command(0), reference)
        for evaluate, origin, tolerance, angular in (
            (path.measured, START, .00005, .0002), (path.command, reference, .0004, .005)
        ):
            p0 = self.solver.tip_position("left", origin, torso)
            r0 = forward("left", origin)[1]
            for t in np.linspace(0., 1., 121):
                q = evaluate(float(t))
                p = self.solver.tip_position("left", q, torso)
                self.assertLess(math.dist(np.subtract(p, p0), [0., 0., -.1*t]), tolerance)
                self.assertLess(np.max(abs(forward("left", q)[1] - r0)), angular)
                np.testing.assert_allclose(np.subtract(path.command(t), path.measured(t)),
                                           np.subtract(reference, START), atol=1e-12)

    def test_long_path_has_continuous_velocity_and_acceleration_and_bounded_jerk(self):
        path = self.solver.plan("left", START, "z", -100, [0.]*4, START, self.solver.limits["left"])
        # One-sided derivatives recover the exact slope and curvature of each cubic.
        for t in (1/6, 2/6, 3/6, 4/6, 5/6):
            derivatives = []
            for h in (-.001, .001):
                a, b, c, d = (np.array(path.command(t + i*h)) for i in range(4))
                derivatives.append([(-11*a+18*b-9*c+2*d)/(6*h), (2*a-5*b+4*c-d)/h**2])
            np.testing.assert_allclose(*derivatives, atol=1e-8, rtol=0)
        limits = (.15, .5, 2.5)
        duration = path.duration(*limits)
        progress = np.linspace(0., 1., 1001)
        samples = [path.command(t**4*(35-84*t+70*t**2-20*t**3)) for t in progress]
        for order, bound in enumerate(limits, 1):
            peak = np.max(abs(np.diff(samples, n=order, axis=0))) / (duration/1000)**order
            self.assertLessEqual(peak, bound)

    def test_long_path_rejects_a_shift_outside_command_tolerance(self):
        reference = START.copy()
        reference[3] += .0045  # Starts within 3 mm, but reaches over 0.4 mm of path error.
        with self.assertRaisesRegex(IKPlanRejected, "路径或朝向"):
            self.solver.plan("left", START, "z", -100, [0.]*4, reference, self.solver.limits["left"])

    def test_spline_control_hull_checks_bias_between_safe_knots(self):
        # All knots are <= 0.2 rad. An interior control reaches ~0.252 rad,
        # inside the 0.5 degree margin only before adding the holding bias.
        knots = [[x] + [0.]*6 for x in (0., 0., .2, .2, 0., 0., 0.)]
        limits = [(-2., .262)] * 7
        CartesianPath(knots, [0.]*7, limits)
        with self.assertRaisesRegex(IKPlanRejected, "限位"):
            CartesianPath(knots, [.003] + [0.]*6, limits)

    def test_long_move_solves_once_and_shares_its_deadline_with_validation(self):
        solve = self.solver._waypoints
        command = CartesianPath.command
        for validation_delay in (.040, .055):
            with self.subTest(validation_delay=validation_delay), \
                    patch("bridge.kinematics.time.monotonic", return_value=0.) as clock:
                def delayed_solve(*args, **kwargs):
                    points = solve(*args, **kwargs)
                    clock.return_value += .055
                    return points

                def delayed_command(path, s):
                    if s == 1:
                        clock.return_value += validation_delay
                    return command(path, s)

                with patch.object(self.solver, "_waypoints", side_effect=delayed_solve) as planning, \
                        patch.object(CartesianPath, "command", delayed_command):
                    args = ("left", START, "z", -100, [0.]*4, START, self.solver.limits["left"])
                    if validation_delay == .040:
                        path = self.solver.plan(*args)
                        self.assertEqual(path.command(0), START)
                    else:
                        with self.assertRaisesRegex(IKPlanRejected, r"超时.*110\.00 ms"):
                            self.solver.plan(*args)
                    self.assertEqual(planning.call_count, 1)

    def test_nonfinite_start_rotation_invalidates_the_path(self):
        chain = self.solver._chains["left"]
        forward_fk = chain.forward
        def faulty(q):
            p, r, jac = forward_fk(q)
            # FK validation uses the fitted pose rather than the IK iterate.
            if isinstance(q, list) and q == START:
                r[0, 0] = math.nan
            return p, r, jac
        with patch.object(chain, "forward", side_effect=faulty):
            with self.assertRaisesRegex(ValueError, "数值异常"):
                self.solver.plan("left", START, "z", -100, [0.]*4, START, self.solver.limits["left"])

    def test_all_waypoints_share_one_deadline(self):
        clock = 10.
        def advance():
            nonlocal clock
            clock += .005
            return clock
        with patch("bridge.kinematics.time.monotonic", side_effect=advance):
            with self.assertRaisesRegex(IKPlanRejected, "超时"):
                self.solver.plan("left", START, "z", 5, [0.]*4, START, self.solver.limits["left"])

    def test_rotated_torso_preserves_base_direction_and_orientation(self):
        torso = [.12, .27, -.38, .51]
        base_r = np.eye(3)
        for angle in torso:
            base_r = base_r @ rotate("z", .3) @ rotate("y", .1) @ rotate("z", angle)
        for side in ("left", "right"):
            p, r = forward(side, START)
            for index, axis in enumerate("xyz"):
                for mm in (-5, 5):
                    q = self.solver.solve(side, START, axis, mm, torso)
                    end_p, end_r = forward(side, q)
                    np.testing.assert_allclose(base_r @ (end_p - p), np.eye(3)[index] * mm / 1000,
                                               atol=2e-5)
                    np.testing.assert_allclose(base_r @ end_r, base_r @ r, atol=5e-5)

    def test_tip_position_includes_rotated_torso_translation_without_jacobian(self):
        torso = [.12, .27, -.38, .51]
        origin, rotation = np.zeros(3), np.eye(3)
        for angle in torso:
            origin += rotation[:, 2] * .11
            rotation = rotation @ rotate("z", .3) @ rotate("y", .1) @ rotate("z", angle)
        chain = type(self.solver._chains["left"])
        with patch.object(chain, "forward", side_effect=AssertionError("unneeded Jacobian")), \
                patch.object(np.linalg, "svd", side_effect=AssertionError("unneeded SVD")), \
                patch("pathlib.Path.open", side_effect=AssertionError("uncached model")):
            for side in ("left", "right"):
                for q in (START, [0.] * 7):
                    tip = self.solver.tip_position(side, q, torso)
                    self.assertIsInstance(tip, list)
                    self.assertEqual(len(tip), 3)
                    self.assertTrue(all(type(x) is float and math.isfinite(x) for x in tip))
                    expected = origin + rotation @ forward(side, q)[0]
                    np.testing.assert_allclose(tip, expected, rtol=0, atol=1e-12)

    def test_tip_position_rejects_unknown_arm_or_invalid_feedback(self):
        for side, q, torso in (
            ("unknown", START, [0.] * 4), ("left", START[:6], [0.] * 4),
            ("right", [math.inf] * 7, [0.] * 4), ("left", [3.] * 7, [0.] * 4),
            ("left", START, None), ("left", START, [math.nan] * 4),
            ("left", START, [True] * 4), ("left", START, [3.] * 4),
        ):
            with self.assertRaises(ValueError) as caught:
                self.solver.tip_position(side, q, torso)
            self.assertIs(type(caught.exception), ValueError)

    def test_ecu_specific_torso_origin_affects_both_gripper_positions(self):
        # Synthetic variants differ only in the origin of the first torso joint.
        versions = {"r1pro_2026.urdf": fixture(),
                    "r1pro.urdf": fixture().replace('xyz="0 0 .11"', 'xyz=".04 0 .14"', 1)}

        def open_model(path, mode):
            self.assertEqual(mode, "rb")
            if path.name == "hardware.json":
                return io.BytesIO(b'{"R1-PRO":{"ECU":"E4"}}')
            return io.BytesIO(versions[path.name].encode())

        with patch("pathlib.Path.open", autospec=True, side_effect=open_model):
            alternate = ArmKinematics()
        torso = [.1, .4, .2, -.3]
        for side in ("left", "right"):
            initial = self.solver.tip_position(side, START, torso)
            corrected = alternate.tip_position(side, START, torso)
            np.testing.assert_allclose(np.subtract(corrected, initial), [.04, 0., .03], atol=1e-12)

    def test_invalid_request(self):
        for side, q, axis, mm in (
            ("both", START, "x", 1), ("left", START, "xy", 1),
            ("right", START[:-1], "x", 1), ("left", [float("nan")] * 7, "x", 3),
            ("left", [True] * 7, "y", 3), ("right", [99] * 7, "y", 4),
            *(("left", START, "z", step) for step in (True, 0, -201, 201, 1.2, "2")),
        ):
            with self.assertRaises(ValueError) as caught:
                self.solver.solve(side, q, axis, mm)
            self.assertIs(type(caught.exception), ValueError)
        for torso in ([], [0.] * 3, [True] * 4, [99.] * 4, [math.nan] * 4):
            with self.assertRaises(ValueError) as caught:
                self.solver.solve("left", START, "x", 1, torso)
            self.assertIs(type(caught.exception), ValueError)

    def test_singular_or_near_limit_start(self):
        self.assertTrue(issubclass(IKPlanRejected, ValueError))
        for q in ([0.] * 7, [-2.699, *START[1:]], [*START[:-1], 2.799]):
            with self.assertRaises(IKPlanRejected):
                self.solver.solve("left", q, "x", 1)

    def test_out_of_bounds_feedback_and_numeric_faults_are_not_plan_rejections(self):
        with self.assertRaises(ValueError) as caught:
            self.solver.solve("left", [-2.701, *START[1:]], "x", 1)
        self.assertIs(type(caught.exception), ValueError)
        for issue in (np.linalg.LinAlgError, FloatingPointError):
            with patch.object(np.linalg, "svd", side_effect=issue):
                with self.assertRaises(ValueError) as caught:
                    self.solver.solve("left", START, "x", 1)
                self.assertIs(type(caught.exception), ValueError)
        for bad in (math.nan, math.inf):
            u, s, vt = np.eye(6), np.ones(6), np.eye(6, 7)
            s[0] = bad
            with patch.object(np.linalg, "svd", return_value=(u, s, vt)):
                with self.assertRaises(ValueError) as caught:
                    self.solver.solve("left", START, "x", 1)
                self.assertIs(type(caught.exception), ValueError)

    def test_large_joint_excursion_does_not_bypass_singularity_or_path_checks(self):
        q = [0., 0., 0., -.25, 0., 0., 0.]
        end = self.solver.solve("left", q, "z", 20)
        self.assertGreater(max(abs(a-b) for a,b in zip(end,q)), math.radians(5))
        with self.assertRaisesRegex(IKPlanRejected, "奇异"):
            self.solver.solve("left", q, "z", -20)
        # Reaching the endpoint alone is insufficient when intermediate
        # samples of the fitted path leave the Cartesian tolerance.
        with self.assertRaisesRegex(IKPlanRejected, "路径或朝向"):
            self.solver.plan("left", q, "z", 20, [0.]*4, q, self.solver.limits["left"])

    def test_goal_must_respect_limit_margin(self):
        solver = load(fixture().replace('lower="-2.7"', 'lower="-1.40"'))
        self.assertEqual(solver.reason, "")
        with self.assertRaisesRegex(IKPlanRejected, "限位"):
            solver.solve("left", START, "z", 20)

    def test_redundancy_spares_joint_near_soft_limit(self):
        xml = fixture()
        index = xml.index('<joint name="left_arm_joint3"')
        restricted = load(xml[:index] + xml[index:].replace('upper="2.8"', 'upper="-0.04"', 1))
        free = self.solver.solve("left", START, "y", 8)
        q = restricted.solve("left", START, "y", 8)
        self.assertLess(abs(q[2] - START[2]), abs(free[2] - START[2]))
        p, r = forward("left", START)
        end_p, end_r = forward("left", q)
        np.testing.assert_allclose(end_p - p, [0., .008, 0.], atol=2e-5)
        np.testing.assert_allclose(end_r, r, atol=5e-5)

    def test_iteration_cap_on_stalled_model(self):
        chain = self.solver._chains["left"]
        with patch.object(chain, "forward", return_value=chain.forward(START)) as fk:
            with self.assertRaisesRegex(IKPlanRejected, "未收敛"):
                self.solver.solve("left", START, "x", 1)
            self.assertEqual(fk.call_count, 8)

    def test_observed_solver_delay_and_under_budget_result_are_accepted(self):
        for delay in (.01258, .0999):
            with self.subTest(delay=delay), patch("bridge.kinematics.time.monotonic",
                    side_effect=[0.] + [delay]*100):
                path = self.solver.plan("left",START,"x",5,[0.]*4,START,self.solver.limits["left"])
                self.assertEqual(path.command(0),START)

    def test_no_late_result_on_scheduler_stall(self):
        with patch("bridge.kinematics.time.monotonic", side_effect=[0., .10034]):
            with self.assertRaisesRegex(IKPlanRejected, r"超时.*100\.34 ms.*100 ms"):
                self.solver.solve("left", START, "x", 1)

    def test_late_svd_refuses_even_a_converged_result(self):
        svd = np.linalg.svd
        with patch("bridge.kinematics.time.monotonic", return_value=0.) as clock:
            def delayed(*args, **kwargs):
                result = svd(*args, **kwargs)
                if call.call_count == 2:
                    clock.return_value = .100
                return result

            with patch.object(np.linalg, "svd", side_effect=delayed) as call:
                with self.assertRaisesRegex(IKPlanRejected, r"超时.*100\.00 ms"):
                    self.solver.solve("left", START, "x", 1)


if __name__ == "__main__":
    unittest.main()
