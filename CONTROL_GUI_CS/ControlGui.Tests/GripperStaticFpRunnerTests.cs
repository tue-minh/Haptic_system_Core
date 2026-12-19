using ControlGui.Core.Haptic;
using ControlGui.Core.Motor;

namespace ControlGui.Tests
{
    [TestClass]
    public class GripperStaticFpRunnerTests
    {
        [TestMethod]
        public void LegacyDefaultsAreBackwardCompatible()
        {
            var cfg = new GripperTransitionConfig();

            Assert.AreEqual(MotorConstants.GripperOpen, cfg.OpenPos);
            Assert.AreEqual(MotorConstants.GripperClose, cfg.ClosePos);
            Assert.AreEqual(150, cfg.Speed);
            Assert.AreEqual(20, cfg.Accel);
            Assert.IsNull(cfg.OpenSpeed);
            Assert.IsNull(cfg.OpenAccel);
            Assert.IsNull(cfg.InitOpenSpeed);
            Assert.IsNull(cfg.MaxForceStopN);
            Assert.IsTrue(cfg.AllowGripStall);
            Assert.AreEqual(1, cfg.Cycles);
            Assert.AreEqual("gripper_transition", cfg.ExperimentType);
        }

        [TestMethod]
        public void OpenAndInitSpeedsFallBackToCloseValues()
        {
            var cfg = new GripperTransitionConfig { Speed = 90, Accel = 15 };

            Assert.AreEqual(90, cfg.ResolvedOpenSpeed);
            Assert.AreEqual(15, cfg.ResolvedOpenAccel);
            Assert.AreEqual(90, cfg.ResolvedInitOpenSpeed);
        }

        [TestMethod]
        public void SeparateCloseOpenAndInitSpeedsAreResolved()
        {
            var cfg = new GripperTransitionConfig
            {
                Speed = 20, Accel = 10,
                OpenSpeed = 30, OpenAccel = 12,
                InitOpenSpeed = 200
            };

            Assert.AreEqual(20, cfg.Speed);
            Assert.AreEqual(10, cfg.Accel);
            Assert.AreEqual(30, cfg.ResolvedOpenSpeed);
            Assert.AreEqual(12, cfg.ResolvedOpenAccel);
            Assert.AreEqual(200, cfg.ResolvedInitOpenSpeed);
        }

        [TestMethod]
        public void SlowRampConfigIsStaticForcePressure()
        {
            var stallOff = new GripperTransitionConfig { AllowGripStall = false };
            var openSpeedSet = new GripperTransitionConfig { OpenSpeed = 20 };

            Assert.IsFalse(stallOff.AllowGripStall);
            Assert.AreEqual("static_force_pressure", stallOff.ExperimentType);
            Assert.AreEqual("static_force_pressure", openSpeedSet.ExperimentType);
        }

        [TestMethod]
        public void CyclesAndMaxForceStopRoundTrip()
        {
            var cfg = new GripperTransitionConfig { Cycles = 3, MaxForceStopN = 15.0 };

            Assert.AreEqual(3, cfg.Cycles);
            Assert.AreEqual(15.0, cfg.MaxForceStopN);
        }

        [TestMethod]
        public void MoveTimeoutScalesWithTravelAndSlowSpeed()
        {
            var cfg = new GripperTransitionConfig { OpenPos = 55, ClosePos = 300 };

            // 245 steps at 20 steps/s: 12.25 s nominal * 2.5 + 3 s
            Assert.AreEqual(245.0 / 20.0 * 2.5 + 3.0, GripperTransitionRunner.MoveTimeoutSec(cfg, 20), 1e-9);
            // Slower ramps never time out earlier than faster ones.
            Assert.IsTrue(GripperTransitionRunner.MoveTimeoutSec(cfg, 10) > GripperTransitionRunner.MoveTimeoutSec(cfg, 20));
            // Speed is floored at 1 step/s, so zero/negative never divides by zero.
            Assert.AreEqual(245.0 * 2.5 + 3.0, GripperTransitionRunner.MoveTimeoutSec(cfg, 0), 1e-9);
        }

        [TestMethod]
        public void StaircaseDefaultsAreOffAndBackwardCompatible()
        {
            var cfg = new GripperTransitionConfig();

            Assert.IsFalse(cfg.UseStaircase);
            Assert.AreEqual(8, cfg.StaircaseSteps);
            Assert.AreEqual(2.5, cfg.StepHoldSec);
            Assert.AreEqual(1.0, cfg.StepSettleSec);
        }

        [TestMethod]
        public void StaircaseConfigFieldsRoundTrip()
        {
            var cfg = new GripperTransitionConfig { UseStaircase = true, StaircaseSteps = 5, StepHoldSec = 3.0, StepSettleSec = 0.5 };

            Assert.IsTrue(cfg.UseStaircase);
            Assert.AreEqual(5, cfg.StaircaseSteps);
            Assert.AreEqual(3.0, cfg.StepHoldSec);
            Assert.AreEqual(0.5, cfg.StepSettleSec);
        }

        [TestMethod]
        public void BuildStaircaseTargetsSpansOpenToClose()
        {
            int[] t = GripperTransitionRunner.BuildStaircaseTargets(55, 300, 8);

            Assert.AreEqual(9, t.Length);
            Assert.AreEqual(55, t[0]);
            Assert.AreEqual(300, t[8]);
            for (int i = 1; i < t.Length; i++) Assert.IsTrue(t[i] > t[i - 1]);
            // Even spacing: every step is 30 or 31 steps (245 / 8 = 30.6).
            for (int i = 1; i < t.Length; i++) Assert.IsTrue(t[i] - t[i - 1] is 30 or 31);
        }

        [TestMethod]
        public void BuildStaircaseTargetsClampsStepsToAtLeastTwo()
        {
            CollectionAssert.AreEqual(new[] { 100, 150, 200 }, GripperTransitionRunner.BuildStaircaseTargets(100, 200, 0));
            CollectionAssert.AreEqual(new[] { 100, 150, 200 }, GripperTransitionRunner.BuildStaircaseTargets(100, 200, 2));
        }

        [TestMethod]
        public void MoveTimeoutIsSymmetricInPositionOrder()
        {
            var a = new GripperTransitionConfig { OpenPos = 55, ClosePos = 420 };
            var b = new GripperTransitionConfig { OpenPos = 420, ClosePos = 55 };

            Assert.AreEqual(GripperTransitionRunner.MoveTimeoutSec(a, 150), GripperTransitionRunner.MoveTimeoutSec(b, 150), 1e-9);
        }
    }
}
