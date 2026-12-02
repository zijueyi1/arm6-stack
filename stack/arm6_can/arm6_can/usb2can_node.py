#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# SPDX-License-Identifier: MIT

import sys
try:
    import moteus
except ImportError:
    # The moteus python package is a runtime dependency; there is no
    # fallback path here on purpose (see docs/BUILD-NOTES.md).
    print("Import moteus failed")
    sys.exit(1)

import rclpy
from rclpy.node import Node
import asyncio
import threading
import json
import math
import argparse
import time
import traceback
import csv
import os
import tempfile

from arm6_msgs.srv import InitUsb2Can, WriteUsb2Can, ReadUsb2Can
from sensor_msgs.msg import JointState

# Input Modes (Kept for compatibility with launch files)
INPUT_MODE_PASSTHROUGH = 1
INPUT_MODE_TRAP_TRAJ = 5
DEFAULT_INPUT_MODE = INPUT_MODE_PASSTHROUGH

# Moteus controller base gains configured in motors/dual_encoder_test_6.txt.
# Runtime kp_des / kd_des are expressed in OUTPUT-shaft physical units and
# converted to moteus MIT-mode scales relative to these base values.
DEFAULT_KP_NOMINAL = 900.0
DEFAULT_KD_NOMINAL = 9.0

DEFAULT_VEL_LIMIT = 0.4    # turns/s  (~2.51 rad/s, matches joint_limits.yaml)
DEFAULT_ACCEL_LIMIT = 0.4  # turns/s^2 (~2.51 rad/s^2, matches joint_limits.yaml)
                            # used in trap_traj mode; disabled in passthrough mode
DEFAULT_KP_DES = 2600.0
DEFAULT_KD_DES = 30.0
DEFAULT_MAX_TORQUE = 5.0   # Nm output-shaft cap to avoid early saturation at KP=2600
DEFAULT_GRAV_K2_HINT = 1.35
DEFAULT_GRAV_K3_HINT = 0.30

class MoteusWorker:
    def __init__(self, interface: str, channel: str, motor_ids: list, vel_limit: float, accel_limit: float,
                 input_mode: int = DEFAULT_INPUT_MODE,
                 kp_des: float = DEFAULT_KP_DES, kd_des: float = DEFAULT_KD_DES,
                 kp_nominal: float = DEFAULT_KP_NOMINAL,
                 kd_nominal: float = DEFAULT_KD_NOMINAL,
                 max_torque: float = DEFAULT_MAX_TORQUE,
                 ff_torques: dict = None,
                 grav_k2: float = 0.0, grav_k3: float = 0.0,
                 cycle_log_enabled: bool = False, cycle_log_path: str = '',
                 logger=None):
        self.interface = interface
        self.channel = channel
        self.motor_ids = motor_ids
        self.vel_limit = vel_limit
        self.accel_limit = accel_limit
        self.input_mode = input_mode
        self.kp_des = kp_des
        self.kd_des = kd_des
        self.kp_nominal = kp_nominal
        self.kd_nominal = kd_nominal
        self.max_torque = max_torque
        # Static feedforward torque map {motor_id: Nm}; active on J2/J3 when grav_k2 == 0
        self.ff_torques = ff_torques if ff_torques is not None else {}
        # Dynamic gravity compensation (cosine model replacing static ff_torques on J2/J3):
        #   tau_J2 = grav_k2 * cos(j2)        (J2 shoulder + forearm)
        #   tau_J3 = grav_k3 * cos(j2 + j3)   (J3 forearm)
        # Suggested starting values: grav_k2 ~ 1.35 Nm, grav_k3 ~ 0.30 Nm (tune on hardware)
        self.grav_k2 = grav_k2   # J2 gravity gain (Nm); 0 disables dynamic comp
        self.grav_k3 = grav_k3   # J3 gravity gain (Nm); 0 disables dynamic comp
        self.cycle_log_enabled = cycle_log_enabled
        self.cycle_log_path = cycle_log_path
        self.logger = logger
        
        self.transport = None
        self.controllers = {}
        self.enabled = False
        self.last_sent_positions = {}
        
        # Threading for asyncio
        self.loop = asyncio.new_event_loop()
        self.thread = threading.Thread(target=self._run_loop, daemon=True)
        
        self.commands_lock = threading.Lock()
        self.pending_commands = []
        self.last_cmds = []  # cached last command batch for keepalive resend when idle
        
        self._shutdown_event = threading.Event()
        self._last_cmd_time = 0.0  # monotonic timestamp of most recent command batch

    def start(self):
        self.thread.start()
        # Wait a brief moment to let transport initialize
        time.sleep(0.5)
        
    def _run_loop(self):
        asyncio.set_event_loop(self.loop)
        self.loop.run_until_complete(self._async_main())
        
    async def _async_main(self):
        try:
            self.transport = moteus.get_singleton_transport()
            if self.logger:
                self.logger.info("Initialized Moteus transport (auto-detect, same as webgui)")
        except Exception as e:
            if self.logger:
                self.logger.error(f"Transport initialization failed: {e}")
            return
            
        qr = moteus.QueryResolution()
        qr.q_current = moteus.INT16
        qr.motor_temperature = moteus.INT16
        
        for node_id in self.motor_ids:
            self.controllers[node_id] = moteus.Controller(
                id=node_id, transport=self.transport, query_resolution=qr)
            self.last_sent_positions[node_id] = None
            
        # Send initial stops to clear any existing faults
        stops = [c.make_stop() for c in self.controllers.values()]
        if stops:
            try:
                await self.transport.cycle(stops)
            except Exception as e:
                print(f"Error sending init stop: {e}")
                
        await asyncio.sleep(0.1)
        print("Moteus transport initialized")

        # Auto-enable: position=nan holds current joint position to prevent gravity drop at startup
        # Keeps watchdog alive (servo.timeout_s=0.1s) until MoveIt2 publishes first joint_state
        hold_cmds = [
            c.make_position(
                position=math.nan,
                velocity=0.0,
                maximum_torque=self.max_torque,
                query=True
            )
            for c in self.controllers.values()
        ]
        if hold_cmds:
            try:
                await self.transport.cycle(hold_cmds)
                print("[INIT] Auto-enable: all joints holding current position (prevent arm drop)")
                self.last_cmds = hold_cmds   # cached until MoveIt2 takes over
            except Exception as e:
                print(f"[INIT] Auto-enable warning: {e}")
        
        cycle_count = 0
        empty_count = 0
        _CYCLE_PERIOD = 0.010  # 100 Hz target period (10 ms)
        _target_t = time.monotonic() + _CYCLE_PERIOD  # absolute cycle deadline

        # Moteus cycle timing log (CSV): records cycle time, dt, command count, feedback
        _log_path = self.cycle_log_path or os.path.join(tempfile.gettempdir(), 'arm6_can_cycle_log.csv')
        _log_enabled = self.cycle_log_enabled   # parameter cycle_log_enabled
        _log_file = None
        _log_writer = None
        _log_max_rows = 100000  # cap log at 100k rows to bound disk usage
        _prev_cycle_t = None
        if _log_enabled:
            try:
                os.makedirs(os.path.dirname(_log_path), exist_ok=True)
                _log_file = open(_log_path, 'w', newline='')
                _log_fieldnames = [
                    'cycle', 'timestamp', 'dt_ms', 'num_cmds',
                    'm2_pos', 'm2_vel', 'm3_pos', 'm3_vel', 'm1_pos', 'm1_vel'
                ]
                _log_writer = csv.DictWriter(_log_file, fieldnames=_log_fieldnames)
                _log_writer.writeheader()
                if self.logger:
                    self.logger.info(f"Moteus cycle CSV log: {_log_path}")
            except Exception as e:
                if self.logger:
                    self.logger.warn(f"Could not open cycle log: {e}")
                _log_file = None
                _log_writer = None
        while not self._shutdown_event.is_set():
            cmds = []
            with self.commands_lock:
                if self.pending_commands:
                    cmds = list(self.pending_commands)
                    self.pending_commands.clear()
                    self.last_cmds = cmds  # update keepalive cache
                    self.last_cmd_time = time.monotonic()  # timestamp of last new command
                elif self.last_cmds:
                    # Resend previous command to maintain Moteus position-hold mode.
                    # Without keepalive frames within servo.timeout_s (0.1s), motors enter kStopped.
                    cmds = list(self.last_cmds)
            
            if cmds:
                empty_count = 0
                try:
                    results = await asyncio.wait_for(self.transport.cycle(cmds), timeout=0.5)
                    cycle_count += 1
                    now_t = time.monotonic()

                    # Write Moteus cycle CSV row
                    if _log_writer is not None and cycle_count <= _log_max_rows:
                        try:
                            _dt_ms = (now_t - _prev_cycle_t) * 1000.0 if _prev_cycle_t else 0.0
                            _prev_cycle_t = now_t
                            _row = {
                                'cycle':     cycle_count,
                                'timestamp': now_t,
                                'dt_ms':     round(_dt_ms, 3),
                                'num_cmds':  len(cmds),
                                'm2_pos': '', 'm2_vel': '',
                                'm3_pos': '', 'm3_vel': '',
                                'm1_pos': '', 'm1_vel': '',
                            }
                            if results:
                                for r in results:
                                    # Motor ID is read from r.id directly
                                    _mid = getattr(r, 'id', None)
                                    _pos = r.values.get(moteus.Register.POSITION, '')
                                    _vel = r.values.get(moteus.Register.VELOCITY, '')
                                    if _mid in (1, 2, 3):
                                        _row[f'm{_mid}_pos'] = round(float(_pos) * 2 * math.pi, 5) if _pos != '' else ''
                                        _row[f'm{_mid}_vel'] = round(float(_vel) * 2 * math.pi, 5) if _vel != '' else ''
                            _log_writer.writerow(_row)
                            if cycle_count % 1000 == 0:
                                _log_file.flush()
                            if cycle_count == _log_max_rows:
                                if self.logger:
                                    self.logger.warn(f"Cycle log reached {_log_max_rows} rows, stopping log.")
                        except Exception as log_e:
                            # Do not let CSV logging errors interrupt motor control
                            if cycle_count <= 3 and self.logger:
                                self.logger.warn(f"Cycle log error (suppressed): {log_e}")

                    # Log response every 50 cycles using WARN level
                    if cycle_count % 50 == 1:
                        if results:
                            for r in results:
                                mode = r.values.get(moteus.Register.MODE, '?')
                                pos = r.values.get(moteus.Register.POSITION, '?')
                                vel = r.values.get(moteus.Register.VELOCITY, '?')
                                fault = r.values.get(moteus.Register.FAULT, '?')
                                if self.logger:
                                    self.logger.warn(f"[DIAG] cycle#{cycle_count} sent {len(cmds)} cmds, response: mode={mode} pos={pos} vel={vel} fault={fault}")
                        else:
                            if self.logger:
                                self.logger.warn(f"[DIAG] cycle#{cycle_count} sent {len(cmds)} cmds, NO RESPONSE!")
                except asyncio.TimeoutError:
                    if self.logger:
                        self.logger.warn(f"[DIAG] cycle#{cycle_count} timeout waiting for Moteus response (>0.5s).")
                except asyncio.CancelledError:
                    raise
                except Exception as e:
                    if self.logger:
                        self.logger.error(f"Error in moteus transport cycle: {e}")
                    else:
                        print(f"Error in moteus transport cycle: {e}")
            else:
                empty_count += 1
                if empty_count == 200:
                    if self.logger:
                        self.logger.warn(f"[DIAG] No commands received for ~1s (cycle_count so far: {cycle_count})")
                    empty_count = 0

            # Absolute deadline scheduling to absorb CAN jitter across cycles
            _now = time.monotonic()
            _sleep_t = max(0.0, _target_t - _now)
            await asyncio.sleep(_sleep_t)
            _target_t += _CYCLE_PERIOD  # advance fixed period deadline

        # Close CSV log file
        if _log_file is not None:
            try:
                _log_file.flush()
                _log_file.close()
                if self.logger:
                    self.logger.info(f"Moteus cycle log closed: {_log_path} ({cycle_count} cycles)")
            except Exception:
                pass

    def enable_all(self):
        self.enabled = True
        
    def disable_all(self):
        self.enabled = False
        with self.commands_lock:
            self.pending_commands = [c.make_stop() for c in self.controllers.values()]
            
    def apply_joint_commands(self, commands):
        if not self.enabled:
            return

        moteus_cmds = []

        # MiT Mode Parameters
        kp_scale = self.kp_des / self.kp_nominal
        kd_scale = self.kd_des / self.kd_nominal
        use_traj_limits = (self.input_mode == INPUT_MODE_TRAP_TRAJ)

        # Dynamic gravity compensation: compute cosine gravity torque from J2/J3 commands
        # Model: tau_J2 = k2 * cos(j2), tau_J3 = k3 * cos(j2 + j3)
        grav_ff = {}
        if self.grav_k2 > 0.0:
            j2_rad = 0.0
            j3_rad = 0.0
            for mid, pos_turns, _, __, ___ in commands:
                if mid == 2:
                    j2_rad = pos_turns * 2 * math.pi
                elif mid == 3:
                    j3_rad = pos_turns * 2 * math.pi
            grav_ff[2] = self.grav_k2 * math.cos(j2_rad)
            if self.grav_k3 > 0.0:
                grav_ff[3] = self.grav_k3 * math.cos(j2_rad + j3_rad)

        for motor_id, pos_turns, vel_turns_s, torque_nm, accel in commands:
            if motor_id in self.controllers:
                c = self.controllers[motor_id]

                moveit_ff = torque_nm if (torque_nm is not None and not math.isnan(torque_nm)) else 0.0

                # Feedforward priority: dynamic gravity comp (J2/J3) > static ff_torques
                if motor_id in grav_ff:
                    static_ff = grav_ff[motor_id]
                else:
                    static_ff = self.ff_torques.get(motor_id, 0.0)

                m_ff_torque = moveit_ff + static_ff

                raw_accel = accel if (accel is not None and not math.isnan(accel)) else self.accel_limit
                if use_traj_limits:
                    m_accel_limit = None if (raw_accel <= 0.0) else max(0.0, raw_accel)
                    m_velocity_limit = None if (self.vel_limit <= 0.0) else self.vel_limit
                else:
                    # MoveIt / ros2_control already interpolates discrete positions/velocities;
                    # disable internal moteus profiling in passthrough mode to avoid tracking lag.
                    m_accel_limit = None
                    m_velocity_limit = None

                moteus_cmds.append(c.make_position(
                    position=pos_turns,
                    velocity=vel_turns_s,
                    kp_scale=kp_scale,
                    kd_scale=kd_scale,
                    feedforward_torque=m_ff_torque,
                    maximum_torque=self.max_torque,
                    velocity_limit=m_velocity_limit,
                    accel_limit=m_accel_limit,
                    query=True
                ))

        if moteus_cmds:
            with self.commands_lock:
                self.pending_commands = moteus_cmds

    def shutdown(self):
        self._shutdown_event.set()
        # Thread will exit after finishing cycle naturally


class USB2CANNode(Node):
    def __init__(self, input_mode: int = DEFAULT_INPUT_MODE, vel_limit: float = DEFAULT_VEL_LIMIT,
                 accel_limit: float = DEFAULT_ACCEL_LIMIT,
                 kp_des: float = DEFAULT_KP_DES, kd_des: float = DEFAULT_KD_DES,
                 kp_nominal: float = DEFAULT_KP_NOMINAL,
                 kd_nominal: float = DEFAULT_KD_NOMINAL,
                 max_torque: float = DEFAULT_MAX_TORQUE,
                 ff_torques_json: str = '{}',
                 grav_k2: float = 0.0, grav_k3: float = 0.0):
        super().__init__('usb2can_node')

        # Declare parameters
        self.declare_parameter('interface', 'socketcan')
        self.declare_parameter('channel', 'can0')
        self.declare_parameter('motor_config_json', '{"1":30.0,"2":50.0,"3":50.0,"4":30.0,"5":30.0,"6":30.0}')
        self.declare_parameter('joint_names', ['Joint1', 'Joint2', 'Joint3', 'Joint4', 'Joint5', 'Joint6'])
        self.declare_parameter('vel_limit', vel_limit)
        self.declare_parameter('accel_limit', accel_limit)
        self.declare_parameter('kp_des', kp_des)
        self.declare_parameter('kd_des', kd_des)
        self.declare_parameter('kp_nominal', kp_nominal)
        self.declare_parameter('kd_nominal', kd_nominal)
        self.declare_parameter('max_torque', max_torque)
        self.declare_parameter('input_mode', input_mode)
        self.declare_parameter('ff_torques_json', ff_torques_json)
        # Dynamic gravity compensation gains (vary with joint angle)
        self.declare_parameter('grav_k2', grav_k2)
        self.declare_parameter('grav_k3', grav_k3)
        # Optional cycle timing log; off by default and never written to a
        # fixed absolute path.
        self.declare_parameter('cycle_log_enabled', False)
        self.declare_parameter('cycle_log_path', '')

        self.srv_init = self.create_service(InitUsb2Can, 'init_usb2can', self.init_usb2can_callback)
        self.srv_write = self.create_service(WriteUsb2Can, 'write_usb2can', self.write_usb2can_callback)
        self.srv_read = self.create_service(ReadUsb2Can, 'read_usb2can', self.read_usb2can_callback)

        # Get parameter values
        interface = self.get_parameter('interface').value
        channel = self.get_parameter('channel').value
        motor_config_json = self.get_parameter('motor_config_json').value
        self.joint_names = self.get_parameter('joint_names').value
        self.vel_limit = self.get_parameter('vel_limit').value
        self.accel_limit = self.get_parameter('accel_limit').value
        self.kp_des = self.get_parameter('kp_des').value
        self.kd_des = self.get_parameter('kd_des').value
        self.kp_nominal = self.get_parameter('kp_nominal').value
        self.kd_nominal = self.get_parameter('kd_nominal').value
        self.max_torque = self.get_parameter('max_torque').value
        self.input_mode = self.get_parameter('input_mode').value
        grav_k2_val = self.get_parameter('grav_k2').value
        grav_k3_val = self.get_parameter('grav_k3').value
        self.cycle_log_enabled = self.get_parameter('cycle_log_enabled').value
        self.cycle_log_path = self.get_parameter('cycle_log_path').value

        if self.kp_nominal <= 0.0 or self.kd_nominal <= 0.0:
            raise ValueError(
                f"kp_nominal/kd_nominal must be > 0, got "
                f"{self.kp_nominal}/{self.kd_nominal}"
            )

        def _sanitize_gravity_coeff(name: str, value: float) -> float:
            if not math.isfinite(value):
                self.get_logger().warn(f"{name}={value} is not finite, forcing to 0.0")
                return 0.0
            if self.max_torque > 0.0 and abs(value) > self.max_torque:
                self.get_logger().warn(
                    f"{name}={value:.3f} Nm exceeds max_torque={self.max_torque:.3f} Nm; "
                    f"clamping to ±{self.max_torque:.3f} Nm. "
                    f"Expected starting values are around k2≈{DEFAULT_GRAV_K2_HINT:.2f}, "
                    f"k3≈{DEFAULT_GRAV_K3_HINT:.2f}."
                )
                return math.copysign(self.max_torque, value)
            return value

        grav_k2_val = _sanitize_gravity_coeff('grav_k2', grav_k2_val)
        grav_k3_val = _sanitize_gravity_coeff('grav_k3', grav_k3_val)

        # Parse static feedforward torque map
        ff_torques_json = self.get_parameter('ff_torques_json').value
        try:
            ff_torques_raw = json.loads(ff_torques_json)
            ff_torques = {int(k): float(v) for k, v in ff_torques_raw.items()}
        except (json.JSONDecodeError, ValueError) as e:
            self.get_logger().warn(f"Invalid ff_torques_json: {e}, using zero feedforward")
            ff_torques = {}
        if ff_torques:
            self.get_logger().info(f"Static feedforward torques: { {f'J{k}': v for k, v in ff_torques.items()} } Nm")
        if grav_k2_val > 0:
            self.get_logger().info(
                f"Dynamic gravity compensation enabled: k2={grav_k2_val:.3f} Nm, k3={grav_k3_val:.3f} Nm"
                f" [tau_J2=k2*cos(J2), tau_J3=k3*cos(J2+J3)]"
            )
        
        try:
            config_dict = json.loads(motor_config_json)
            self.motor_ids = [int(k) for k in config_dict.keys()]
        except (json.JSONDecodeError, ValueError) as e:
            self.get_logger().error(f"Invalid motor_config_json format: {e}")
            self.motor_ids = [1, 2, 3, 4, 5, 6]
        
        input_mode_name = 'TRAP_TRAJ' if self.input_mode == INPUT_MODE_TRAP_TRAJ else 'PASSTHROUGH'
        self.get_logger().info(f"Initializing USB2CAN with interface: {interface}, channel: {channel}")
        self.get_logger().info(f"Motor IDs: {self.motor_ids}")
        self.get_logger().info(f"Input mode: {input_mode_name}")
        self.get_logger().info(f"Velocity limit: {self.vel_limit} turns/s, Accel limit: {self.accel_limit} turns/s^2")
        self.get_logger().info(f"Max torque: {self.max_torque} Nm")
        self.get_logger().info(
            f"MiT Config: Kp_des={self.kp_des}, Kd_des={self.kd_des}, "
            f"kp_scale={self.kp_des / self.kp_nominal:.3f}, "
            f"kd_scale={self.kd_des / self.kd_nominal:.3f}, "
            f"base=({self.kp_nominal}, {self.kd_nominal})"
        )
        
        try:
            # Initialize MoteusWorker using the asyncio thread
            self.moteus_worker = MoteusWorker(
                interface=interface,
                channel=channel,
                motor_ids=self.motor_ids,
                vel_limit=self.vel_limit,
                accel_limit=self.accel_limit,
                input_mode=self.input_mode,
                kp_des=self.kp_des,
                kd_des=self.kd_des,
                kp_nominal=self.kp_nominal,
                kd_nominal=self.kd_nominal,
                max_torque=self.max_torque,
                ff_torques=ff_torques,
                grav_k2=grav_k2_val,
                grav_k3=grav_k3_val,
                cycle_log_enabled=self.cycle_log_enabled,
                cycle_log_path=self.cycle_log_path,
                logger=self.get_logger()
            )
            self.moteus_worker.start()
            self.get_logger().info("Successfully initialized Moteus background worker")
            
            # Enable all motors by default
            self.moteus_worker.enable_all()
            self.get_logger().info(f"Enabled all motors with vel_limit: {self.vel_limit} turns/s")
            
            # Keep queue depth = 1 (KEEP_LAST=1) so stale commands do not queue up and cause jumps
            self.joint_state_sub = self.create_subscription(
                JointState,
                'joint_states',
                self.joint_state_callback,
                1  # depth=1: retain latest command frame only
            )
            
        except Exception as e:
            self.get_logger().error(f"Failed to initialize USB2CAN MoteusWorker: {str(e)}")
            raise
    
    def joint_state_callback(self, msg: JointState):
        # Check if we have all expected joints
        if not all(name in msg.name for name in self.joint_names):
            self.get_logger().warn("Received joint states don't contain all expected joints")
            return
        
        commands = []
        for i, joint_name in enumerate(self.joint_names):
            try:
                joint_index = msg.name.index(joint_name)
                # Ensure we have data for this joint
                joint_position_rad = msg.position[joint_index] if len(msg.position) > joint_index else 0.0
                joint_velocity_rad = msg.velocity[joint_index] if len(msg.velocity) > joint_index else 0.0
                
                # Check if effort (torque) is provided in the message
                joint_effort_nm = msg.effort[joint_index] if len(msg.effort) > joint_index else None
                
                # Acceleration is generally not provided in standard sensor_msgs/JointState
                # If you use a custom message or trajectory message, you can map it here.
                joint_accel = None
                
                # Motor IDs are 1-6 corresponding to joints 1-6
                motor_id = i + 1
                if motor_id in self.motor_ids:
                    # Moteus firmware already handles reduction, just convert rad to turns
                    motor_turns = joint_position_rad / (2 * math.pi)
                    motor_vel_turns_s = joint_velocity_rad / (2 * math.pi)
                    
                    # You might also want to apply the (-1) direction flip to torque if relevant
                    if motor_id == 1:
                        cmd = (motor_id, motor_turns * -1, motor_vel_turns_s * -1, joint_effort_nm, joint_accel)
                    else:
                        # For MiT mode, effort is used as feedforward_torque which is a signed value, 
                        # so it should be flipped to match position/velocity direction
                        ff_effort_nm = -joint_effort_nm if joint_effort_nm is not None else None
                        cmd = (motor_id, motor_turns * 1, motor_vel_turns_s * 1, ff_effort_nm, joint_accel)
                        
                    commands.append(cmd)
                        
            except (ValueError, IndexError) as e:
                self.get_logger().error(f"Error processing joint state for {joint_name}: {str(e)}")

        if commands:
            self.moteus_worker.apply_joint_commands(commands)

    def init_usb2can_callback(self, request, response):
        self.get_logger().info(f"Init USB2CAN callback: action={request.action}")
        if hasattr(self, 'moteus_worker'):
            if request.action == 'stop':
                self.moteus_worker.disable_all()
            elif request.action == 'start':
                self.moteus_worker.enable_all()
        response.success = True
        return response

    def write_usb2can_callback(self, request, response):
        if not hasattr(self, 'moteus_worker'):
            response.success = False
            return response
        response.success = True  
        return response

    def read_usb2can_callback(self, request, response):
        response.pos_commands = [0.0] * 6
        response.vel_commands = [0.0] * 6
        response.success = True  
        return response

    def on_shutdown(self):
        self.get_logger().info("Shutting down USB2CAN controller (moteus)")
        if hasattr(self, 'moteus_worker'):
            self.moteus_worker.disable_all()
            self.moteus_worker.shutdown()

def main(args=None):
    # Parse command line arguments
    parser = argparse.ArgumentParser(description='USB2CAN Node for Moteus motor control')
    parser.add_argument(
        '--input-mode', 
        type=str, 
        choices=['trap_traj', 'passthrough'],
        default='passthrough',
        help='Input mode: passthrough (recommended for MoveIt) or trap_traj'
    )
    parser.add_argument(
        '--vel-limit',
        type=float,
        default=DEFAULT_VEL_LIMIT,
        help=f'Velocity limit in turns/s (default: {DEFAULT_VEL_LIMIT})'
    )
    parser.add_argument(
        '--accel-limit',
        type=float,
        default=DEFAULT_ACCEL_LIMIT,
        help=f'Acceleration limit in turns/s^2 (default: {DEFAULT_ACCEL_LIMIT})'
    )
    parser.add_argument(
        '--kp-des',
        type=float,
        default=DEFAULT_KP_DES,
        help=f'Desired output-shaft Kp in MIT mode (default: {DEFAULT_KP_DES})'
    )
    parser.add_argument(
        '--kd-des',
        type=float,
        default=DEFAULT_KD_DES,
        help=f'Desired output-shaft Kd in MIT mode (default: {DEFAULT_KD_DES})'
    )
    parser.add_argument(
        '--config-kp-base',
        type=float,
        default=DEFAULT_KP_NOMINAL,
        help=(
            'Base servo.pid_position.kp stored in moteus config. '
            f'Default: {DEFAULT_KP_NOMINAL}'
        )
    )
    parser.add_argument(
        '--config-kd-base',
        type=float,
        default=DEFAULT_KD_NOMINAL,
        help=(
            'Base servo.pid_position.kd stored in moteus config. '
            f'Default: {DEFAULT_KD_NOMINAL}'
        )
    )
    parser.add_argument(
        '--ff-torques',
        type=str,
        default='{}',
        help='Static per-joint feedforward torques (Nm) as JSON {"motor_id": Nm}; overridden on J2/J3 when --grav-k2 > 0'
    )
    parser.add_argument(
        '--grav-k2',
        type=float,
        default=0.0,
        help=(
            'Dynamic gravity gain k2 (Nm): tau_J2 = k2 * cos(J2). '
            f'Nominal estimate ~{DEFAULT_GRAV_K2_HINT:.2f}; overrides J2 static ff_torques (default: 0=disabled)'
        )
    )
    parser.add_argument(
        '--grav-k3',
        type=float,
        default=0.0,
        help=(
            'Dynamic gravity gain k3 (Nm): tau_J3 = k3 * cos(J2+J3). '
            f'Nominal estimate ~{DEFAULT_GRAV_K3_HINT:.2f}; active only when --grav-k2 > 0 (default: 0=disabled)'
        )
    )
    parser.add_argument(
        '--max-torque',
        type=float,
        default=DEFAULT_MAX_TORQUE,
        help=f'Default maximum torque limit (Nm) for startup hold and runtime (default: {DEFAULT_MAX_TORQUE})'
    )
    
    # Parse known args to allow ROS2 args to pass through
    parsed_args, remaining_args = parser.parse_known_args(args)
    
    input_mode = INPUT_MODE_PASSTHROUGH if parsed_args.input_mode == 'passthrough' else INPUT_MODE_TRAP_TRAJ
    vel_limit = parsed_args.vel_limit
    accel_limit = parsed_args.accel_limit
    kp_des = parsed_args.kp_des
    kd_des = parsed_args.kd_des
    kp_nominal = parsed_args.config_kp_base
    kd_nominal = parsed_args.config_kd_base
    ff_torques_json = parsed_args.ff_torques
    max_torque = parsed_args.max_torque
    grav_k2 = parsed_args.grav_k2
    grav_k3 = parsed_args.grav_k3
    
    rclpy.init(args=remaining_args)
    node = None
    
    try:
        node = USB2CANNode(input_mode=input_mode, vel_limit=vel_limit, accel_limit=accel_limit,
                           kp_des=kp_des, kd_des=kd_des,
                           kp_nominal=kp_nominal, kd_nominal=kd_nominal,
                           max_torque=max_torque,
                           ff_torques_json=ff_torques_json,
                           grav_k2=grav_k2, grav_k3=grav_k3)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        if node is not None:
            node.get_logger().error(f"Error in USB2CAN moteus node: {str(e)}")
        else:
            print(f"Error creating USB2CAN moteus node: {str(e)}")
    finally:
        if node is not None:
            node.on_shutdown()
            node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
