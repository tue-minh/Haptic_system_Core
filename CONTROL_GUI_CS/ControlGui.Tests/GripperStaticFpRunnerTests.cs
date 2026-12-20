using System.Diagnostics;
using ControlGui.Core.Haptic;
using ControlGui.Core.Motor;
using ControlGui.Core.Paxini;
using Microsoft.Data.Sqlite;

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

        [TestMethod]
        public void ManualSensorOnlyRunsWithoutServoAndCompletesOnStop()
        {
            Assert.AreEqual("static_fp_manual", new GripperTransitionConfig { ManualSensorOnly = true }.ExperimentType);

            string tempDir = Path.Combine(Path.GetTempPath(), "gripper_manual_" + Guid.NewGuid().ToString("N"));
            string dbPath = Path.Combine(tempDir, "manual.db");
            var motor = new MotorWorker("MOCK_PORT", mock: true, pollHz: 30.0);
            motor.Start();
            GripperTransitionRunner? runner = null;
            try
            {
                Thread.Sleep(250);

                int tick = 0;
                SensorReading Left()
                {
                    int i = Interlocked.Increment(ref tick);
                    double fx = 0.2 + 0.05 * i;
                    double fz = 1.0 + 0.5 * Math.Sin(i * 0.25);
                    return Reading(i, fx, fz);
                }
                SensorReading Right()
                {
                    int i = Volatile.Read(ref tick);
                    double fx = -0.1 - 0.03 * i;
                    double fz = 0.5 + 0.4 * Math.Cos(i * 0.3);
                    return Reading(i, fx, fz);
                }

                runner = new GripperTransitionRunner(motor, new GripperTransitionConfig
                {
                    ManualSensorOnly = true,
                    ChamberTag = "A_Tip",
                    SampleRateHz = 50.0,
                    DbPath = dbPath,
                }, Left, Right);

                runner.Start();
                Thread.Sleep(300);
                runner.Stop();

                var sw = Stopwatch.StartNew();
                while (runner.GetStatus().Running && sw.ElapsedMilliseconds < 3000)
                    Thread.Sleep(20);

                var final = runner.GetStatus();
                Assert.AreEqual("completed", final.State);
                Assert.IsTrue(final.SampleCount > 5, $"Expected > 5 samples, got {final.SampleCount}");

                using (var conn = new SqliteConnection($"Data Source={dbPath}"))
                {
                    conn.Open();
                    Assert.AreEqual("static_fp_manual", Scalar(conn, "SELECT value FROM experiment_meta WHERE key = 'experiment_type'"));
                    Assert.AreEqual("manual", Scalar(conn, "SELECT value FROM experiment_meta WHERE key = 'ramp_mode'"));

                    long total = Convert.ToInt64(Scalar(conn, "SELECT COUNT(*) FROM samples"));
                    Assert.IsTrue(total > 0);
                    Assert.AreEqual(total, Convert.ToInt64(Scalar(conn, "SELECT COUNT(*) FROM samples WHERE phase = 'Manual'")));
                    Assert.AreEqual(total, Convert.ToInt64(Scalar(conn, "SELECT COUNT(*) FROM samples WHERE servo_pos = 0")));
                }
            }
            finally
            {
                runner?.Dispose();
                motor.Shutdown();
                SqliteConnection.ClearAllPools();
                try { if (Directory.Exists(tempDir)) Directory.Delete(tempDir, true); } catch { }
            }
        }

        private static SensorReading Reading(int i, double fx, double fz) => new(
            i * 0.02,
            DateTimeOffset.UtcNow.ToUnixTimeMilliseconds() / 1000.0,
            fx, 0.0, fz, Math.Sqrt(fx * fx + fz * fz), 0.0, double.NaN,
            double.NaN, double.NaN, double.NaN, double.NaN, double.NaN, 0, 0, null);

        private static object? Scalar(SqliteConnection conn, string sql)
        {
            using var cmd = conn.CreateCommand();
            cmd.CommandText = sql;
            return cmd.ExecuteScalar();
        }
    }
}
