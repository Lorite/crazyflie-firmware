import math
import cffirmware

class EstimatorKalmanEmulator:
    """
    This class emulates the behavior of estimator_kalman.c and is used as a helper to enable testing of the kalman
    core functionatlity. Estimator_kalman.c is tightly coupled to FreeRTOS (using
    tasks for instance) and can not really be tested on this level, instead this class can be used to drive the
    kalman core functionality.

    The class emulates the measurement queue, the main loop in the task and the various calls to kalman core.

    Methods are named in a similar way to the functions in estimator_kalman.c to make it easier to understand
    how they are connected.

    """
    def __init__(self, anchor_positions=None) -> None:
        self.anchor_positions = anchor_positions
        self.accSubSampler = cffirmware.Axis3fSubSampler_t()
        self.gyroSubSampler = cffirmware.Axis3fSubSampler_t()
        self.coreData = cffirmware.kalmanCoreData_t()
        self.outlierFilterState = cffirmware.OutlierFilterTdoaState_t()

        self.TDOA_ENGINE_MEASUREMENT_NOISE_STD = 0.30
        self.PREDICT_RATE = 100
        self.PREDICT_STEP_MS = 1000 / self.PREDICT_RATE

        self.EXT_POS_STD_DEV = 0.01
        self.EXT_QUAT_STD_DEV = 4.5e-3

        # Flow deck defaults, as in flowdeck_v1v2.c (fixed std, one 10 ms frame per sample)
        self.FLOW_STD_FIXED = 2.0
        self.FLOW_DT = 0.01

        # Latest gyro sample, used by the flow update as in estimator_kalman.c
        self.gyro_latest = cffirmware.Axis3f()

        # Set to False while the drone is on the ground (supervisorIsFlying() in the firmware)
        self.quad_is_flying = True

        self._is_initialized = False

    def run_one_1khz_iteration(self, sensor_samples) -> tuple[float, cffirmware.state_t]:
        """
        Run one iteration of the estimation loop (runs at 1kHz)

        Args:
            sensor_samples : a list of samples to be consumed. The samples with time stamps that are used in this
                             iteration will be popped from the list.

        Returns:
            tuple[float, cffirmware.state_t]: A tuple containing the time stamp of this iteration and the
                                              estimated state
        """
        if not self._is_initialized:
            first_sample = sensor_samples[0]
            time_ms = int(first_sample[1]['timestamp'])
            self._lazy_init(time_ms)

        # Simplification: the caller sets quad_is_flying (default True, always flying)
        quad_is_flying = self.quad_is_flying

        if self.now_ms > self.next_prediction_ms:
            cffirmware.axis3fSubSamplerFinalize(self.accSubSampler)
            cffirmware.axis3fSubSamplerFinalize(self.gyroSubSampler)

            cffirmware.kalmanCorePredict(self.coreData, self.coreParams, self.accSubSampler.subSample,
                                         self.gyroSubSampler.subSample, self.now_ms, quad_is_flying)

            self.next_prediction_ms += self.PREDICT_STEP_MS

        cffirmware.kalmanCoreAddProcessNoise(self.coreData, self.coreParams, self.now_ms)

        self._update_queued_measurements(self.now_ms, sensor_samples)

        cffirmware.kalmanCoreFinalize(self.coreData)

        # Main loop called at 1000 Hz in the firmware
        self.now_ms += 1

        external_state = cffirmware.state_t()
        acc_latest = cffirmware.Axis3f()
        cffirmware.kalmanCoreExternalizeState(self.coreData, external_state, acc_latest)

        return self.now_ms, external_state

    @staticmethod
    def zranger2_std_dev(distance: float) -> float:
        """The range noise model of zranger2.c (the Flow deck v2)"""
        exp_point_a, exp_std_a = 2.5, 0.0025
        exp_point_b, exp_std_b = 4.0, 0.2
        exp_coeff = math.log(exp_std_b / exp_std_a) / (exp_point_b - exp_point_a)
        return exp_std_a * (1.0 + math.exp(exp_coeff * (distance - exp_point_a)))

    def _lazy_init(self, sample_time_ms):
        self.now_ms = sample_time_ms
        self.next_prediction_ms = self.now_ms + self.PREDICT_STEP_MS

        GRAVITY_MAGNITUDE = 9.81
        DEG_TO_RAD = math.pi / 180.0
        cffirmware.axis3fSubSamplerInit(self.accSubSampler, GRAVITY_MAGNITUDE)
        cffirmware.axis3fSubSamplerInit(self.gyroSubSampler, DEG_TO_RAD)

        self.coreParams = cffirmware.kalmanCoreParams_t()
        cffirmware.kalmanCoreDefaultParams(self.coreParams)
        # Note: If the emulator is used with data from a deck that uses roll/pitch/yaw zero reversion, this should be
        # set to a non-zero value to behave like the CF. See estimatorKalmanInit() in estimator_kalman.c
        # self.coreParams.AttitudeReversion = 0.001

        cffirmware.outlierFilterTdoaReset(self.outlierFilterState)
        self.configure_core_params(self.coreParams)
        cffirmware.kalmanCoreInit(self.coreData, self.coreParams, self.now_ms)

        self._is_initialized = True

    def configure_core_params(self, core_params) -> None:
        """Hook to change the default core parameters before kalmanCoreInit(), override as needed"""
        pass

    def _update_queued_measurements(self, now_ms: int, sensor_samples):
        # Continue processing as long as there is data
        while len(sensor_samples):
            # Peek at the first sample without removing it
            sample = sensor_samples[0]
            time_ms = int(sample[1]['timestamp'])

            # If the sample is ready to be processed (past or present time)
            if time_ms <= now_ms:
                sensor_samples.pop(0)  # Now it's safe to remove it
                self._update_with_sample(sample, now_ms)
            else:
                # The next sample is in the future; stop processing for this step
                return

    def _update_with_sample(self, sample, now_ms):
        if sample[0] == 'estTDOA':
            tdoa_data = sample[1]
            tdoa = cffirmware.tdoaMeasurement_t()

            tdoa.anchorIdA = int(tdoa_data['idA'])
            tdoa.anchorIdB = int(tdoa_data['idB'])
            tdoa.anchorPositionA = self.anchor_positions[tdoa.anchorIdA]
            tdoa.anchorPositionB = self.anchor_positions[tdoa.anchorIdB]
            tdoa.distanceDiff = float(tdoa_data['distanceDiff'])
            tdoa.stdDev = self.TDOA_ENGINE_MEASUREMENT_NOISE_STD

            cffirmware.kalmanCoreUpdateWithTdoa(self.coreData, tdoa, now_ms, self.outlierFilterState)

        elif sample[0] == 'estAcceleration':
            acc_data = sample[1]

            acc = cffirmware.Axis3f()
            acc.x = float(acc_data['acc.x'])
            acc.y = float(acc_data['acc.y'])
            acc.z = float(acc_data['acc.z'])

            cffirmware.axis3fSubSamplerAccumulate(self.accSubSampler, acc)

        elif sample[0] == 'estGyroscope':
            gyro_data = sample[1]

            gyro = cffirmware.Axis3f()
            gyro.x = float(gyro_data['gyro.x'])
            gyro.y = float(gyro_data['gyro.y'])
            gyro.z = float(gyro_data['gyro.z'])

            cffirmware.axis3fSubSamplerAccumulate(self.gyroSubSampler, gyro)
            self.gyro_latest = gyro

        elif sample[0] == 'estTOF':
            tof_data = sample[1]
            tof = cffirmware.tofMeasurement_t()
            tof.timestamp = int(tof_data['timestamp'])
            tof.distance = float(tof_data['distance'])
            tof.stdDev = float(tof_data.get('stdDev', self.zranger2_std_dev(tof.distance)))

            cffirmware.kalmanCoreUpdateWithTof(self.coreData, tof)

        elif sample[0] == 'estFlow':
            flow_data = sample[1]
            flow = cffirmware.flowMeasurement_t()
            flow.timestamp = int(flow_data['timestamp'])
            flow.dpixelx = float(flow_data['dpixelx'])
            flow.dpixely = float(flow_data['dpixely'])
            flow.stdDevX = float(flow_data.get('stdDevX', self.FLOW_STD_FIXED))
            flow.stdDevY = float(flow_data.get('stdDevY', self.FLOW_STD_FIXED))
            flow.dt = float(flow_data.get('dt', self.FLOW_DT))

            cffirmware.kalmanCoreUpdateWithFlow(self.coreData, flow, self.gyro_latest)

        elif sample[0] == 'estExtPose':
            ext_pose = cffirmware.poseMeasurement_t()
            ext_quat = cffirmware.quaternion_t()

            pose_data = sample[1]

            ext_pose.x = float(pose_data['pos_x'])
            ext_pose.y = float(pose_data['pos_y'])
            ext_pose.z = float(pose_data['pos_z'])

            ext_quat.x = float(pose_data['quat_x'])
            ext_quat.y = float(pose_data['quat_y'])
            ext_quat.z = float(pose_data['quat_z'])
            ext_quat.w = float(pose_data['quat_w'])

            ext_pose.quat = ext_quat

            ext_pose.stdDevPos = float(pose_data.get('stdDevPos', self.EXT_POS_STD_DEV))
            ext_pose.stdDevQuat = float(pose_data.get('stdDevQuat', self.EXT_QUAT_STD_DEV))

            cffirmware.kalmanCoreUpdateWithPose(self.coreData, ext_pose)

        else:
            print(f"Unhandled measurement!: {sample[0]}")
