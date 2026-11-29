"""Python API for the shidou_sdk robot control protocol.

Thin wrapper over the C ABI in _abi.py: it converts Python lists into the
(pointer, length) pairs the ABI expects, copies borrowed views into plain
Python objects before they expire, and keeps the callback trampolines alive
for as long as the C side may call them.

Conventions:

- Blocking handshakes (enable, stop, set_mode, set_namespace, get_state)
  either succeed or raise ShidouError carrying the SDK's own message for this
  call; the same failures come back from the C++ SDK as a false-valued
  Result.
- send_* are best-effort target streams: they return True when the frame was
  published and False otherwise, so a streaming loop does not pay for
  exceptions on every frame.
- Callbacks run on zenoh session threads (feedback, fsm_state) or on the
  telemetry watchdog thread (stale): they must not block, and must not call
  the blocking methods above.
- close() owns the handle lifetime: it waits for the calls already inside C,
  then destroys the handle and releases the session that handle opened, and
  anything called afterwards raises ShidouError. Callers never have to keep
  close() away from other threads, callbacks excepted: a session release is
  not allowed on a zenoh session thread.
"""

import contextlib
import ctypes
import enum
import threading

from . import _abi
from ._abi import lib

# Trampolines handed to the C side are never released: clearing or replacing a
# callback does not wait for an invocation that already started (the shim
# snapshots the slot and calls it outside its lock), so freeing the Python
# object could leave C calling a freed thunk. They are tiny and few - a
# program would have to re-register callbacks in a hot loop to notice.
_RETAINED = []

# The first description-asset fetch allocates this much. When the robot
# reports a larger asset, the wrapper fetches again into a buffer of the
# reported size: the C side only sees a caller-owned buffer and never caches
# the response.
_ASSET_BUFFER_BYTES = 1 << 20


class ShidouError(RuntimeError):
    """An SDK operation failed; the message is the SDK's own error text."""


class ControlMode(enum.IntEnum):
    """Control modes, each with an FSM state of the same name.

    A mode state is entered with set_mode(), which the robot's control thread
    applies on its next tick; it works from ENABLED or another mode state, and
    from STOP only after enable(). enable(mode) does not switch the mode: it
    lands in ENABLED with that law holding the entry pose, so a following
    set_mode(mode) only changes state. Every state accepts only its own mode's
    targets: MIT targets in MIT, CSP targets in CSP, position targets in PP.
    Sending a target never switches the mode.
    """

    MIT = 0
    CSP = 1
    PP = 2


class Config:
    """Session configuration.

    None leaves the SDK default in place (robot_address 192.168.168.168:7447,
    mode "client", scouting off, namespace "robot168", log level "info"). The
    namespace must match the robot-side bridge configuration exactly; an
    empty string means "no prefix", which is different from the default.
    """

    def __init__(self, robot_address=None, mode=None, enable_scouting=False,
                 namespace=None, log_level=None):
        self.robot_address = robot_address
        self.mode = mode
        self.enable_scouting = enable_scouting
        self.namespace = namespace
        self.log_level = log_level


class RobotState:
    """Snapshot from Robot.get_state(): the service response plus telemetry.

    The per-motor arrays (motor_ids, positions, velocities, torques,
    control_mode, control_mode_confidence) are index-aligned with each other.
    control_mode_confidence is confirmed / requested / unknown; only confirmed
    means the device accepted the mode. Both mode arrays are empty against a
    robot that does not report them.
    """

    def __repr__(self):
        return ("RobotState(fsm_state={!r}, motor_ids={!r}, positions={!r}, "
                "has_feedback={!r}, feedback_age_ms={!r})").format(
                    self.fsm_state, self.motor_ids, self.positions,
                    self.has_feedback, self.feedback_age_ms)


class JointFeedback:
    """One joint_states sample; all arrays are index-aligned with motor_ids."""

    def __repr__(self):
        return ("JointFeedback(motor_ids={!r}, position={!r}, enabled={!r}, "
                "online={!r})").format(self.motor_ids, self.position,
                                       self.enabled, self.online)


def _encode(text):
    """str -> bytes for a const char* field; None stays NULL (SDK default)."""
    return None if text is None else text.encode("utf-8")


def _read_string_call(function, handle):
    """Two-call convention: ask for the size, then read into a buffer."""
    need = function(handle, None, 0)
    if need <= 0:
        return ""
    buf = ctypes.create_string_buffer(need)
    function(handle, buf, need)
    return buf.value.decode("utf-8", "replace")


def _state_from(view):
    state = RobotState()
    state.fsm_state = _abi.read_string(view.fsm_state)
    state.arm_info = _abi.read_string(view.arm_info)
    state.gripper_info = _abi.read_string(view.gripper_info)
    state.motor_ids = _abi.read_array(view.motor_ids, view.motor_ids_len)
    state.positions = _abi.read_array(view.positions, view.positions_len)
    state.velocities = _abi.read_array(view.velocities, view.velocities_len)
    state.torques = _abi.read_array(view.torques, view.torques_len)
    state.library_status = view.library_status
    state.control_freq_hz = view.control_freq_hz
    state.control_cycle_avg_ms = view.control_cycle_avg_ms
    state.control_cycle_max_ms = view.control_cycle_max_ms
    state.cycle_overruns = view.cycle_overruns
    state.model = _abi.read_string(view.model)
    state.body_info = _abi.read_string(view.body_info)
    state.has_feedback = view.has_feedback == 1
    state.feedback_seq = view.feedback_seq
    state.feedback_age_ms = view.feedback_age_ms
    state.control_mode = _abi.read_string_array(view.control_mode, view.control_mode_len)
    state.control_mode_confidence = _abi.read_string_array(
        view.control_mode_confidence, view.control_mode_confidence_len)
    return state


def _feedback_from(view):
    feedback = JointFeedback()
    feedback.motor_ids = _abi.read_array(view.motor_ids, view.motor_ids_len)
    feedback.position = _abi.read_array(view.position, view.position_len)
    feedback.velocity = _abi.read_array(view.velocity, view.velocity_len)
    feedback.effort = _abi.read_array(view.effort, view.effort_len)
    feedback.enabled = _abi.read_array(view.enabled, view.enabled_len)
    feedback.online = _abi.read_array(view.online, view.online_len)
    feedback.fault_code = _abi.read_array(view.fault_code, view.fault_code_len)
    feedback.temperature = _abi.read_array(view.temperature, view.temperature_len)
    return feedback


def init_logging(level):
    """Applies a spdlog level ("trace".."off") to the SDK loggers."""
    lib.shidou_init_logging(level.encode("utf-8"))


def shutdown():
    """Kept for callers written against older releases: a no-op now.

    Every Robot owns the session it opened, so there is no process-wide
    session left to close. The call stays safe at any point, including while
    handles are open.
    """
    lib.shidou_shutdown()


class Robot:
    """A robot client.

    Creating one opens a zenoh session of its own, so several Robots can live
    in one process, each with its own configuration, and closing a handle
    releases the session it opened - not any other handle's. Closing is
    synchronous and now includes that release, which closes the transport:
    milliseconds for a local/peer session, seconds when the robot address
    stopped answering. Call close() from a thread of your own, never from a
    callback. The handle lifetime is owned by close(): it waits for the calls
    already in flight, refuses the ones that follow, and may be called from
    any thread that is not a zenoh session callback.
    """

    def __init__(self, config=None):
        self._handle = None
        self._callbacks = {}
        # Handle-lifetime gate: every use of the handle goes through _lease(),
        # and close() destroys it only once no lease is out. _active_calls
        # counts the calls that are inside C right now; _closing is set for
        # good by the first close(); _destroyed marks the end of destruction.
        self._lifecycle = threading.Condition()
        self._active_calls = 0
        self._closing = False
        self._destroyed = False
        # Out-structs borrow per-handle storage that the next call of the same
        # kind refills, so the call and the copy out of it must not interleave
        # with another thread doing the same. get_state and last_feedback use
        # separate C-side storage, hence separate locks: a slow get_state does
        # not stall a telemetry read.
        self._state_lock = threading.Lock()
        self._feedback_lock = threading.Lock()
        raw = _abi.new(_abi.ShidouConfig)
        if config is not None:
            raw.robot_address = _encode(config.robot_address)
            raw.mode = _encode(config.mode)
            raw.enable_scouting = 1 if config.enable_scouting else 0
            raw.namespace_ = _encode(config.namespace)
            raw.log_level = _encode(config.log_level)
        handle = lib.shidou_create(ctypes.byref(raw))
        if not handle:
            raise ShidouError(_read_string_call(lib.shidou_last_error, None))
        self._handle = handle

    # -- lifecycle ---------------------------------------------------------

    @contextlib.contextmanager
    def _lease(self, or_none=False):
        """Leases the handle for one operation on it.

        Every C entry point that takes the handle goes through here. The lease
        is what makes close() safe: the handle cannot be destroyed while one
        is out, and a lease cannot start on a closed - or closing - handle; it
        raises ShidouError instead, so callers keep seeing one error for "no
        handle left". With or_none a closed handle leases as None, for the two
        entry points that accept a null handle and fall back to process-wide
        state (ready, last_error).
        """
        with self._lifecycle:
            if self._closing or self._handle is None:
                if not or_none:
                    raise ShidouError("the robot handle is closed")
                handle = None
            else:
                handle = self._handle
            self._active_calls += 1
        try:
            yield handle
        finally:
            with self._lifecycle:
                self._active_calls -= 1
                if self._active_calls == 0:
                    self._lifecycle.notify_all()

    def _call(self, function, *args):
        """One C entry point on this handle, under a lease."""
        with self._lease() as handle:
            return function(handle, *args)

    @property
    def ready(self):
        """True when the comm objects were created.

        A failed creation leaves its reason in last_error() (the session's
        own message when it could not be opened, the robot's otherwise) and
        logs the same cause at error level.
        """
        with self._lease(or_none=True) as handle:
            return handle is not None and lib.shidou_ready(handle) == 1

    def last_error(self):
        """Most recent failure message, whichever operation produced it.

        Sticky, exactly as the C++ SDK reports it: a success never clears it,
        so it is a diagnostic record, not the outcome of the last call. The
        exception text of a failed blocking call is that call's own message.
        A failed creation records why here as well, and a later failure
        replaces that record like any other. A handle that was created ready
        reports "" until something fails.
        """
        with self._lease(or_none=True) as handle:
            return _read_string_call(lib.shidou_last_error, handle)

    def close(self):
        """Destroys the handle once every call in flight has returned.

        Idempotent; it also releases the session the handle opened, closing
        the transport synchronously - fast for a local session, seconds when
        the robot address stopped answering. A call that is already inside C
        is waited for; a call that arrives after this point raises. Closers
        that arrive concurrently all return only once the handle is gone.
        Not from a callback: a session release is not allowed on a zenoh
        session thread.
        """
        with self._lifecycle:
            if self._closing:
                # Another thread is closing or has closed it: wait, so that
                # returning from close() means the handle is destroyed.
                while not self._destroyed:
                    self._lifecycle.wait()
                return
            self._closing = True
            while self._active_calls:
                self._lifecycle.wait()
            handle = self._handle
            # No lease can start from here on, so the handle is unreachable
            # and destroying it needs no lock.
            self._handle = None
        if handle is not None:
            lib.shidou_destroy(handle)
        with self._lifecycle:
            self._destroyed = True
            self._lifecycle.notify_all()
        # Retired, not dropped: an invocation that started before the destroy
        # is not waited for (see _RETAINED).
        _RETAINED.extend(self._callbacks.values())
        self._callbacks.clear()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()
        return False

    # -- FSM handshakes ----------------------------------------------------

    def set_namespace(self, namespace):
        """Rebuilds the comm objects under a new keyexpr prefix.

        Call only with no other operation on this robot in flight; the
        telemetry cache is cleared on success.
        """
        rc = self._call(lib.shidou_set_namespace, _encode(namespace) or b"")
        if rc != 0:
            raise ShidouError(self.last_error())

    def enable(self, mode=None, timeout_ms=-1):
        """Handshake to ENABLED; `mode` chooses the law it holds with.

        The robot enables the arm and lands it in ENABLED; this is also how
        STOP is left. Without `mode`, ENABLED holds with the law the family
        auto-detects (LingZu mit, EYOU csp, anything else pp); with `mode`, it
        holds in place with that law - mit damps velocity, csp/pp leave the
        drives' position loop holding at the measured position. No target is
        accepted in ENABLED, and entering a mode state is still set_mode()'s
        job; enable(mode) followed by set_mode(mode) only changes state. The
        token is gated like set_mode's: a law this arm cannot run raises
        ShidouError with the robot's unsupported_mode receipt. While a mode
        state is still moving, an enable is answered rejected_moving and the
        SDK resends until the timeout. Feedback admission: when any registered
        arm motor has been silent for 500 ms (or reports communication loss),
        the robot answers busy naming the motors, and the call raises without
        resending - confirm the arm's power and cabling, then retry.
        timeout_ms < 0 uses the SDK default (5 s).
        """
        if mode is None:
            rc = self._call(lib.shidou_enable, timeout_ms)
        else:
            rc = self._call(lib.shidou_enable_mode, int(mode), timeout_ms)
        if rc != 0:
            raise ShidouError(self.last_error())

    def stop(self, timeout_ms=-1):
        """Handshake to STOP; timeout_ms < 0 uses the SDK default (5 s)."""
        rc = self._call(lib.shidou_stop, timeout_ms)
        if rc != 0:
            raise ShidouError(self.last_error())

    def set_mode(self, mode, timeout_ms=-1):
        """Switches the control mode and waits for its state.

        The robot's control thread applies the switch on its next tick. It
        writes the drives' control mode and re-enables them (a drive only
        accepts a new mode while disabled), so the arm briefly loses torque.
        In STOP it answers busy: this call never enables the arm - call
        enable() first. timeout_ms < 0 uses the SDK default (10 s).
        """
        rc = self._call(lib.shidou_set_mode, int(mode), timeout_ms)
        if rc != 0:
            raise ShidouError(self.last_error())

    # -- target streams ----------------------------------------------------

    def send_mit(self, motor_ids, positions, velocities=None, torques=None,
                 kps=None, kds=None, sequence=0):
        """Streams one MIT (impedance) target; True when it was published.

        positions is required; the other arrays are optional and, when given,
        must have the same length as motor_ids. sequence 0 lets the SDK
        number the frame; a non-zero value is sent as given and must advance
        every frame (the robot drops frames that do not).
        """
        target = _abi.new(_abi.ShidouMitTarget)
        target.sequence = sequence
        ids, target.motor_ids_len = _abi.array(motor_ids, ctypes.c_uint32)
        target.motor_ids = ids
        values, target.positions_len = _abi.array(positions, ctypes.c_double)
        target.positions = values
        extra, target.velocities_len = _abi.array(velocities, ctypes.c_double)
        target.velocities = extra
        extra, target.torques_len = _abi.array(torques, ctypes.c_double)
        target.torques = extra
        extra, target.kps_len = _abi.array(kps, ctypes.c_double)
        target.kps = extra
        extra, target.kds_len = _abi.array(kds, ctypes.c_double)
        target.kds = extra
        return self._call(lib.shidou_send_mit, ctypes.byref(target)) == 0

    def send_csp(self, motor_ids, positions, velocities=None, torques=None,
                 sequence=0):
        """Streams one CSP target; True when it was published.

        sequence works as in send_mit.
        """
        target = _abi.new(_abi.ShidouCspTarget)
        target.sequence = sequence
        ids, target.motor_ids_len = _abi.array(motor_ids, ctypes.c_uint32)
        target.motor_ids = ids
        values, target.positions_len = _abi.array(positions, ctypes.c_double)
        target.positions = values
        extra, target.velocities_len = _abi.array(velocities, ctypes.c_double)
        target.velocities = extra
        extra, target.torques_len = _abi.array(torques, ctypes.c_double)
        target.torques = extra
        return self._call(lib.shidou_send_csp, ctypes.byref(target)) == 0

    def send_position(self, motor_ids, positions, velocities=None, torques=None,
                      accelerations=None, sequence=0):
        """Streams one Profile Position target; True when it was published.

        sequence works as in send_mit.
        """
        target = _abi.new(_abi.ShidouPositionTarget)
        target.sequence = sequence
        ids, target.motor_ids_len = _abi.array(motor_ids, ctypes.c_uint32)
        target.motor_ids = ids
        values, target.positions_len = _abi.array(positions, ctypes.c_double)
        target.positions = values
        extra, target.velocities_len = _abi.array(velocities, ctypes.c_double)
        target.velocities = extra
        extra, target.torques_len = _abi.array(torques, ctypes.c_double)
        target.torques = extra
        extra, target.accelerations_len = _abi.array(accelerations, ctypes.c_double)
        target.accelerations = extra
        return self._call(lib.shidou_send_position, ctypes.byref(target)) == 0

    def send_gripper(self, motor_ids, open, kps=None, kds=None):
        """Streams one gripper target (open is normalized [0, 1])."""
        target = _abi.new(_abi.ShidouGripperTarget)
        ids, target.motor_ids_len = _abi.array(motor_ids, ctypes.c_uint32)
        target.motor_ids = ids
        values, target.open_len = _abi.array(open, ctypes.c_double)
        target.open = values
        extra, target.kps_len = _abi.array(kps, ctypes.c_double)
        target.kps = extra
        extra, target.kds_len = _abi.array(kds, ctypes.c_double)
        target.kds = extra
        return self._call(lib.shidou_send_gripper, ctypes.byref(target)) == 0

    def send_body(self, wheel_ids=None, velocities=None,
                  pushrod_id=0, position=0.0, velocity=0.0, acceleration=0.0):
        """Streams one body target (hub wheels and/or the pushrod).

        Wheel arrays are optional: a frame may carry only a pushrod target
        (pushrod_id != 0). Empty wheel arrays mean "leave the wheels alone":
        the previous target stays and the 500 ms dead man is not refreshed.
        pushrod_id 0 means "no pushrod target in this frame".
        """
        target = _abi.new(_abi.ShidouBodyTarget)
        ids, target.wheel_ids_len = _abi.array(wheel_ids, ctypes.c_uint32)
        target.wheel_ids = ids
        values, target.velocities_len = _abi.array(velocities, ctypes.c_double)
        target.velocities = values
        target.pushrod_id = pushrod_id
        target.position = position
        target.velocity = velocity
        target.acceleration = acceleration
        return self._call(lib.shidou_send_body, ctypes.byref(target)) == 0

    def send_wheels(self, ids, velocities):
        """Streams one wheel target on the split target_wheels topic.

        ids and velocities are index-aligned; they must have the same length
        and be non-empty (the robot rejects the whole frame on a mismatch).
        The wheels act in the three mode states only, and the robot zeroes
        them after 500 ms without a new frame, so a moving wheel target has to
        be repeated. Do not drive the wheels through both this and send_body
        at once: each body domain is last-write-wins on the robot.
        """
        target = _abi.new(_abi.ShidouWheelTarget)
        wheel_ids, target.ids_len = _abi.array(ids, ctypes.c_uint32)
        target.ids = wheel_ids
        values, target.velocities_len = _abi.array(velocities, ctypes.c_double)
        target.velocities = values
        return self._call(lib.shidou_send_wheels, ctypes.byref(target)) == 0

    def send_pushrod(self, motor_id, position, velocity=0.0, acceleration=0.0):
        """Streams one pushrod position target on the split target_pushrod topic.

        motor_id 0 is rejected: on the wire it means "no target this frame",
        which would make the split frame a no-op. The target latches - the
        drive's position loop holds it without repeat frames - and it acts in
        ENABLED and the three mode states (dropped in STOP). Do not drive the
        pushrod through both this and send_body at once: each body domain is
        last-write-wins on the robot.
        """
        target = _abi.new(_abi.ShidouPushrodTarget)
        target.id = motor_id
        target.position = position
        target.velocity = velocity
        target.acceleration = acceleration
        return self._call(lib.shidou_send_pushrod, ctypes.byref(target)) == 0

    # -- telemetry ---------------------------------------------------------

    def get_state(self, timeout_ms=-1):
        """Returns a RobotState; raises ShidouError on failure.

        Blocks up to timeout_ms (< 0 uses the SDK default, 5 s). Safe to call
        from several threads; a concurrent call waits for this one.
        """
        view = _abi.new(_abi.ShidouState)
        with self._state_lock, self._lease() as handle:
            rc = lib.shidou_get_state(handle, ctypes.byref(view), timeout_ms)
            if rc != 0:
                raise ShidouError(self.last_error())
            return _state_from(view)

    def last_feedback(self):
        """Latest joint_states sample, or None when none has arrived yet.

        Safe to call from several threads; a concurrent call waits for this
        one (it does not wait for get_state).
        """
        view = _abi.new(_abi.ShidouFeedback)
        with self._feedback_lock, self._lease() as handle:
            rc = lib.shidou_last_feedback(handle, ctypes.byref(view))
            if rc < 0:
                raise ShidouError(self.last_error())
            if rc == 0:
                return None
            return _feedback_from(view)

    @property
    def feedback_age_ms(self):
        """Milliseconds since the latest sample; -1.0 when none has arrived."""
        return self._call(lib.shidou_feedback_age_ms)

    @property
    def feedback_seq(self):
        """Number of samples received since the last namespace switch."""
        return self._call(lib.shidou_feedback_seq)

    @property
    def fsm_state(self):
        """Current fsm_state as published by the robot ("" before the first)."""
        with self._lease() as handle:
            return _read_string_call(lib.shidou_fsm_state, handle)

    @property
    def robot_description(self):
        """The robot's URDF text as published on robot_description.

        Empty until the first sample and after set_namespace until the new
        side publishes; the SDK keeps the newest sample only and does not
        parse or validate it.
        """
        with self._lease() as handle:
            return _read_string_call(lib.shidou_robot_description, handle)

    def fetch_description_asset(self, uri, timeout_ms=-1):
        """Fetches one asset of the description snapshot and returns its bytes.

        The URI is passed to the robot verbatim: the SDK does not parse it,
        and the endpoint owns its shape and its checks. Blocks up to
        timeout_ms (< 0 uses the SDK default, 5 s) and raises ShidouError
        with the SDK's message on failure. Every call is one round trip;
        nothing is cached.
        """
        with self._lease() as handle:
            capacity = _ASSET_BUFFER_BYTES
            while True:
                buf = (ctypes.c_ubyte * capacity)()
                size = ctypes.c_size_t()
                rc = lib.shidou_fetch_description_asset(
                    handle, _encode(uri), timeout_ms, buf, capacity,
                    ctypes.byref(size))
                if rc == 0:
                    return ctypes.string_at(buf, size.value)
                if rc != 2:
                    raise ShidouError(self.last_error())
                if size.value <= capacity:
                    # A "too small" answer whose size fits the buffer would
                    # repeat forever; report it as a broken reply instead.
                    raise ShidouError("fetch_description_asset: the robot "
                                      "reported a size that fits the buffer")
                capacity = size.value

    # -- callbacks ---------------------------------------------------------

    def _retire(self, name):
        """Drops a trampoline from the live set without freeing it."""
        previous = self._callbacks.pop(name, None)
        if previous is not None:
            _RETAINED.append(previous)

    def set_feedback_callback(self, callback):
        """Registers callback(feedback) for joint_states; None clears it.

        The callback runs on a zenoh session thread: do not block in it and
        do not call the blocking methods from it. The JointFeedback it
        receives is a plain copy, safe to keep. A callback that has just been
        cleared or replaced may still run once.
        """
        if callback is None:
            with self._lease() as handle:
                lib.shidou_set_feedback_callback(handle, _abi.FEEDBACK_CALLBACK(), None)
                self._retire("feedback")
            return

        def bridge(view, user_data):
            callback(_feedback_from(view.contents))

        trampoline = _abi.FEEDBACK_CALLBACK(bridge)
        with self._lease() as handle:
            # Handing the trampoline over and recording it happen under one
            # lease, so a close() cannot slip between the two and drop it.
            rc = lib.shidou_set_feedback_callback(handle, trampoline, None)
            if rc == 0:
                self._retire("feedback")
                self._callbacks["feedback"] = trampoline
        if rc != 0:
            raise ShidouError(self.last_error())

    def set_fsm_callback(self, callback):
        """Registers callback(state) for fsm_state; None clears it.

        Runs on a zenoh session thread, same rules as set_feedback_callback.
        """
        if callback is None:
            with self._lease() as handle:
                lib.shidou_set_fsm_callback(handle, _abi.FSM_CALLBACK(), None)
                self._retire("fsm")
            return

        def bridge(state, user_data):
            callback(state.decode("utf-8", "replace") if state else "")

        trampoline = _abi.FSM_CALLBACK(bridge)
        with self._lease() as handle:
            rc = lib.shidou_set_fsm_callback(handle, trampoline, None)
            if rc == 0:
                self._retire("fsm")
                self._callbacks["fsm"] = trampoline
        if rc != 0:
            raise ShidouError(self.last_error())

    def set_stale_callback(self, callback, threshold_ms=1000):
        """Registers callback(age_ms) for the staleness watchdog; None clears.

        Fires once per stale transition when no sample arrived for
        threshold_ms, on the telemetry watchdog thread.
        """
        if callback is None:
            with self._lease() as handle:
                lib.shidou_set_stale_callback(handle, 0, _abi.STALE_CALLBACK(), None)
                self._retire("stale")
            return

        def bridge(age_ms, user_data):
            callback(age_ms)

        trampoline = _abi.STALE_CALLBACK(bridge)
        with self._lease() as handle:
            rc = lib.shidou_set_stale_callback(handle, int(threshold_ms), trampoline, None)
            if rc == 0:
                self._retire("stale")
                self._callbacks["stale"] = trampoline
        if rc != 0:
            raise ShidouError(self.last_error())
