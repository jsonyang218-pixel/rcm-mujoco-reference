import copy, json, unittest
import numpy as np
from evidence import log, save
from surface_execution import SurfaceExecution, UNIT
from surface_contract import CONTRACT, validate_contract, admit_label
from surface_teacher import geometry, trace_preview
from scene_inputs import cpu, existing_row


class ExecutionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene, cls.world, _ = existing_row(0)
        cls.snapshot = cpu.snapshot_api.capture_state(cls.scene)

    @classmethod
    def tearDownClass(cls):
        cls.scene.close()

    def setUp(self):
        cpu.snapshot_api.restore_state(self.scene, copy.deepcopy(self.snapshot))
        self.execution = SurfaceExecution(self.scene)

    def pending(self, axis, direction, phase):
        self.setUp()
        motor = self.scene.motor_execution
        b = motor.backend
        handles = list(b.handles); handles[axis] += direction
        before = self.scene.current_task().copy()
        b.consume(b.kin.make_control_message(handles, 'hold'), motor.time_s)
        count = round(phase / .002)
        for i in range(count):
            b.step(.002, motor.time_s + (i + 1) * .002)
        motor.time_s += phase
        actual = self.scene.task_from_encoders(b.robot[:3], reference_task=before)
        self.scene._apply_task_pose(actual)
        motor.actual_velocity = (actual - before) / phase
        return motor, b

    def test_zero_preserves_exact_pending_trajectory_all_axes_and_phases(self):
        for axis in range(3):
            for direction in (-1, 1):
                for phase in (.002, .020, .050):
                    with self.subTest(axis=axis, direction=direction, phase=phase):
                        motor, b = self.pending(axis, direction, phase)
                        before = cpu.snapshot_api.capture_state(self.scene)
                        reference = copy.copy(b); reference.history = []
                        reference.consume(reference.kin.make_control_message(reference.handles, 'hold'), motor.time_s)
                        expected = []
                        for i in range(25):
                            reference.step(.002, motor.time_s + (i + 1) * .002)
                            expected.append((reference.robot, reference._native))
                        m, rows, _ = trace_preview(self.scene, lambda: self.execution.preview_action([0, 0, 0]))
                        self.assertEqual(list(b.target), m.record['quantized_target_robot_ABCE'])
                        self.assertEqual(list(b.handles), m.record['handles_ABCE'])
                        for row, (robot, native) in zip(rows, expected):
                            self.assertEqual(row['robot'], list(robot))
                            np.testing.assert_array_equal(row['native'], native)
                        self.assertEqual(before['backend'], cpu.snapshot_api.capture_state(self.scene)['backend'])

    def test_mixed_action_preserves_only_zero_axes(self):
        motor, b = self.pending(2, 1, .002)
        action = np.array([.02, 0., 0.])
        desired = self.scene.current_task() + action * UNIT
        robot = tuple(int(round(float(v))) for v in self.scene.encoders(desired)) + (0,)
        command = b.command_for_robot_target(robot)
        motion = self.execution.preview_action(action)
        self.assertEqual(motion.record['handles_ABCE'][0], command.handleEncoderA)
        self.assertEqual(motion.record['handles_ABCE'][1:], list(b.handles)[1:])

    def test_explicit_cancel_differs_from_zero(self):
        motor, b = self.pending(2, 1, .002)
        self.assertNotEqual(b.robot, b.target)
        self.assertNotEqual(tuple(self.execution.preview_action([0, 0, 0]).backend.target), b.robot)
        actual = b.robot
        stale = self.execution.continue_pending()
        self.execution.cancel_simulation()
        self.assertEqual(b.target, actual)
        with self.assertRaises(ValueError):
            self.execution.apply(stale)
        self.execution.apply(self.execution.continue_pending())
        self.assertEqual(b.robot, actual)
        self.assertTrue(motor.settled())

    def test_repeated_zero_finishes_then_stays_still(self):
        for axis in range(3):
            for direction in (-1, 1):
                with self.subTest(axis=axis, direction=direction):
                    motor, b = self.pending(axis, direction, .002)
                    goal = b.target
                    encoders = [b.robot]
                    for _ in range(18):
                        self.execution.apply(self.execution.preview_action([0, 0, 0]))
                        self.assertEqual(b.target, goal)
                        encoders.append(b.robot)
                    self.assertTrue(motor.settled())
                    delta = np.diff(np.asarray(encoders), axis=0)
                    self.assertTrue(np.all(direction * delta[:, axis] >= 0))
                    self.assertTrue(np.all(delta[-3:] == 0))

    def test_invalid_actions_and_foreign_motion_rejected(self):
        for action in ([0, 0], [0, 0, np.nan], [0, 0, .031], [np.inf, 0, 0]):
            with self.assertRaises(ValueError):
                self.execution.preview_action(action)
        old = self.scene.motor_execution.preview(self.scene.current_task())
        with self.assertRaises(ValueError):
            self.execution.apply(old)


class ContractTests(unittest.TestCase):
    def test_no_legacy_contract_or_renamed_labels(self):
        self.assertEqual(validate_contract(dict(CONTRACT)), CONTRACT)
        for key, value in (('target_offset_um', 4), ('oct_scale_um', 50),
                           ('execution', 'legacy'), ('target_offset_um', False),
                           ('maximum_penetration_um', float('nan'))):
            bad = dict(CONTRACT); bad[key] = value
            with self.assertRaises(ValueError): validate_contract(bad)
        meta = dict(contract=dict(CONTRACT), raw_source_sha256='a' * 64,
                    label_generator_sha256='b' * 64, label_status='recomputed-and-preview-verified')
        self.assertTrue(admit_label(meta, {'a' * 64}, 'b' * 64))
        for change in (dict(label_status='historical'), dict(raw_source_sha256='c' * 64),
                       dict(label_generator_sha256='c' * 64)):
            with self.assertRaises(ValueError): admit_label(dict(meta, **change), {'a' * 64}, 'b' * 64)

    def test_penetration_boundary_uses_full_path_not_outside_count(self):
        gap = lambda p: p[2] * 1000
        world = np.zeros(3)
        allowed = geometry([[0, 0, .001], [0, 0, -.002]], world, gap)
        self.assertTrue(allowed['penetration_pass'])
        self.assertEqual(allowed['outside_count'], 1)
        self.assertFalse(allowed['puncture_safety_verified'])
        deep = geometry([[0, 0, -.002001], [0, 0, 0]], world, gap)
        self.assertFalse(deep['penetration_pass'])
        with self.assertRaises(ValueError): geometry([[0, 0, np.nan]], world, gap)
        with self.assertRaises(ValueError): geometry([[0, 0, 0]], [0, 0, np.nan], gap)


class LoggedResult(unittest.TextTestResult):
    def addSuccess(self, test):
        super().addSuccess(test)
        log(test.id(), dict(status='passed'))

    def addFailure(self, test, error):
        super().addFailure(test, error)
        log(test.id(), dict(status='failed', detail=self._exc_info_to_string(error, test)))

    def addError(self, test, error):
        super().addError(test, error)
        log(test.id(), dict(status='error', detail=self._exc_info_to_string(error, test)))


if __name__ == '__main__':
    suite = unittest.defaultTestLoader.loadTestsFromModule(__import__(__name__))
    result = unittest.TextTestRunner(verbosity=2, resultclass=LoggedResult).run(suite)
    save('unit_results.json', dict(passed=result.wasSuccessful(), tests=result.testsRun,
                                   failures=len(result.failures), errors=len(result.errors)))
    raise SystemExit(0 if result.wasSuccessful() else 1)
