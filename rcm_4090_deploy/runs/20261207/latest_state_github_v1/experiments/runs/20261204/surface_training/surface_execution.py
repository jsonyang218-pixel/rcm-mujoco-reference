"""Opt-in surface task execution. Never changes legacy MotorExecution semantics."""
import numpy as np

EXECUTION_ID = 'surface-zero-axis-preserve-pending/v1'
UNIT = np.array([np.pi / 180, np.pi / 180, .001])
ACTION_LIMIT = np.array([.2, .1, .03])


class SurfaceExecution:
    def __init__(self, scene):
        if scene.motor_execution is None:
            raise ValueError('Motor execution must be enabled')
        self.scene = scene

    def preview_handles(self, handles, requested_task=None):
        """Use an exact cumulative protocol target, retaining pending motion."""
        motor = self.scene.motor_execution
        backend = motor.backend
        handles = backend._integers(handles)
        delta = tuple(h - a for h, a in zip(handles, backend._anchor_handles))
        robot = backend.kin.validate_manual_jog(backend._anchor_robot, delta)
        motion = motor.preview_robot(robot, requested_task=requested_task)
        # Fail closed on a non-invertible encoder/handle conversion.
        if tuple(motion.record['handles_ABCE']) != handles:
            raise ValueError('Exact handle target cannot round-trip through this encoder branch')
        motion.record['execution_contract'] = EXECUTION_ID
        motion.record['pending_before_robot_ABCE'] = list(backend.target)
        return motion

    def preview_action(self, action):
        """A zero axis keeps its pending handle; nonzero axes are relative to feedback."""
        action = np.asarray(action, dtype=float)
        if action.shape != (3,) or not np.isfinite(action).all():
            raise ValueError('Expected finite ABC action in degrees/degrees/mm')
        if np.any(np.abs(action) > ACTION_LIMIT):
            raise ValueError('Action exceeds the pinned terminal action domain')
        motor = self.scene.motor_execution
        backend = motor.backend
        desired = motor.reference.validate_task(self.scene.current_task() + action * UNIT)
        robot = tuple(int(round(float(v))) for v in self.scene.encoders(desired)) + (0,)
        command = backend.command_for_robot_target(robot)
        handles = [getattr(command, 'handleEncoder' + a) for a in 'ABCE']
        for axis in range(3):
            if action[axis] == 0:
                handles[axis] = backend.handles[axis]
        motion = self.preview_handles(handles, requested_task=desired)
        motion.record['action_deg_deg_mm'] = action.tolist()
        motion.record['zero_axes_preserve_pending'] = (action == 0).tolist()
        return motion

    def continue_pending(self):
        return self.preview_handles(self.scene.motor_execution.backend.handles)

    def apply(self, motion):
        if motion.record.get('execution_contract') != EXECUTION_ID:
            raise ValueError('Motion belongs to another execution contract')
        self.scene.apply_prepared_motor(motion)

    def cancel_simulation(self):
        """Explicit feedback hold; this is not a validated physical brake."""
        self.scene.motor_execution.hold()
