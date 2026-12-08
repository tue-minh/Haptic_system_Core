using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Runtime.InteropServices;
using System.Threading;
using ControlGui.Core.Motor;
using Microsoft.Data.Sqlite;

namespace ControlGui.Core.Haptic
{
    public record StaticCalibrationConfig
    {
        public int ChannelIndex { get; init; } = 0; // 0..4 (A..E)
        public double UMinPercent { get; init; } = 0.0;
        public double UMaxPercent { get; init; } = 100.0;
        public double StepPercent { get; init; } = 5.0;
        public bool IncludeDownBranch { get; init; } = true;
        public int Repeats { get; init; } = 1;
        public double SettleSec { get; init; } = 0.8;
        public double HoldSec { get; init; } = 2.0;
        public double SampleRateHz { get; init; } = 50.0;
        public byte SpiBusId { get; init; } = 1;
        public byte SpiCsIdx { get; init; } = 0;
        public byte SpiPeriodMs { get; init; } = 5;
        public double VrefMv { get; init; } = 3300.0;
        public bool ZeroInactiveChannels { get; init; } = true;
        public TueUsb.HapticMappingConfig? HapticMapping { get; init; } = null;
        public string DbPath { get; init; } = "";

        public string ValveLetter => ChannelIndex >= 0 && ChannelIndex < 5
            ? HapticConstants.ValveLayout[ChannelIndex].Name
            : "?";
    }

    public record StaticCalibrationScheduleItem(
        int StepIdx,
        int RepeatIdx,
        string Direction,
        int DirSign,
        double UPct,
        double SettleSec,
        double HoldSec
    );

    public record StaticCalibrationSample(
        double TimeSec,
        int StepIdx,
        int RepeatIdx,
        string Direction,
        int DirSign,
        bool IsSettling,
        double UPct,
        byte UByte,
        ushort[] Raw,
        double[] Mv
    );

    public record CalibrationSummaryRow(
        int StepIdx,
        int RepeatIdx,
        string Direction,
        int DirSign,
        double UPct,
        byte UByte,
        int NSamples,
        double MeanMv,
        double StdMv
    );

    public record StaticCalibrationStatus(
        bool Running,
        string State,
        string Error,
        int CurrentStep,
        int TotalSteps,
        double CurrentUPct,
        double Progress01,
        long SampleCount,
        long ReadErrors,
        double ActualRateHz,
        string DbPath,
        int ChannelIndex
    );

    public sealed class StaticCalibrationRunner : IDisposable
    {
        [DllImport("winmm.dll", EntryPoint = "timeBeginPeriod")]
        private static extern uint TimeBeginPeriod(uint uMilliseconds);

        [DllImport("winmm.dll", EntryPoint = "timeEndPeriod")]
        private static extern uint TimeEndPeriod(uint uMilliseconds);

        private const int LiveCapacity = 3000;

        private readonly MotorWorker _motor;
        private readonly StaticCalibrationConfig _cfg;
        private readonly Action<string> _log;
        private readonly TueBinaryEncoder _encoder = new();
        private readonly CancellationTokenSource _cts = new();
        private readonly BlockingCollection<StaticCalibrationSample> _dbQueue = new();
        private readonly object _lock = new();

        private readonly List<StaticCalibrationSample> _liveRing = new(LiveCapacity);
        private readonly List<CalibrationSummaryRow> _summary = new();

        private Thread? _runThread;
        private Thread? _dbThread;
        private volatile bool _summaryDirty = false;
        private StaticCalibrationStatus _status;

        private TueUsb.HapticMappingConfig _activeMapping = TueUsb.HapticMappingConfig.Default;

        public StaticCalibrationRunner(
            MotorWorker motor,
            StaticCalibrationConfig config,
            Action<string>? log = null)
        {
            _motor = motor ?? throw new ArgumentNullException(nameof(motor));
            _cfg = config ?? throw new ArgumentNullException(nameof(config));
            _log = log ?? (_ => { });

            string dbPath = string.IsNullOrWhiteSpace(_cfg.DbPath)
                ? Path.Combine("recordings", $"static_cal_valve{_cfg.ValveLetter}_{DateTime.Now:yyyyMMdd_HHmmss}.db")
                : _cfg.DbPath;
            _cfg = _cfg with { DbPath = Path.GetFullPath(dbPath) };

            var schedule = BuildSchedule(_cfg);
            _status = new StaticCalibrationStatus(
                Running: false,
                State: "idle",
                Error: "",
                CurrentStep: 0,
                TotalSteps: schedule.Count,
                CurrentUPct: 0,
                Progress01: 0,
                SampleCount: 0,
                ReadErrors: 0,
                ActualRateHz: 0,
                DbPath: _cfg.DbPath,
                ChannelIndex: _cfg.ChannelIndex);
        }

        public StaticCalibrationConfig Config => _cfg;

        public void Start()
        {
            if (_runThread != null) return;

            Directory.CreateDirectory(Path.GetDirectoryName(_cfg.DbPath)!);
            InitDatabase();

            _dbThread = new Thread(DbWriterLoop)
            {
                IsBackground = true,
                Name = "StaticCalDbWriter"
            };
            _dbThread.Start();

            _runThread = new Thread(ExperimentLoop)
            {
                IsBackground = true,
                Name = "StaticCalibrationRunner",
                Priority = ThreadPriority.AboveNormal
            };
            _runThread.Start();
        }

        public void Stop()
        {
            _cts.Cancel();
        }

        public StaticCalibrationStatus GetStatus()
        {
            lock (_lock) return _status;
        }

        public List<StaticCalibrationSample> GetLiveSamples(int maxCount = 1500)
        {
            lock (_lock)
            {
                if (_liveRing.Count <= maxCount)
                    return new List<StaticCalibrationSample>(_liveRing);
                return _liveRing.GetRange(_liveRing.Count - maxCount, maxCount);
            }
        }

        public List<CalibrationSummaryRow> GetSummary()
        {
            lock (_lock) return new List<CalibrationSummaryRow>(_summary);
        }

        /// <summary>
        /// Builds the staircase schedule: optionally an ascending (u_min -> u_max) branch followed
        /// by a descending (u_max -> u_min) branch, each repeated once per repeat index.
        /// </summary>
        public static List<StaticCalibrationScheduleItem> BuildSchedule(StaticCalibrationConfig cfg)
        {
            double uMin = Math.Clamp(Math.Min(cfg.UMinPercent, cfg.UMaxPercent), 0.0, 100.0);
            double uMax = Math.Clamp(Math.Max(cfg.UMinPercent, cfg.UMaxPercent), 0.0, 100.0);
            double step = Math.Max(0.5, cfg.StepPercent);
            int repeats = Math.Max(1, cfg.Repeats);
            double settle = Math.Max(0.0, cfg.SettleSec);
            double hold = Math.Max(0.0, cfg.HoldSec);

            var upLevels = BuildLevels(uMin, uMax, step);
            var downLevels = new List<double>(upLevels);
            downLevels.Reverse();

            var result = new List<StaticCalibrationScheduleItem>();
            int stepIdx = 0;

            for (int rep = 0; rep < repeats; rep++)
            {
                foreach (double u in upLevels)
                {
                    result.Add(new StaticCalibrationScheduleItem(stepIdx++, rep, "up", +1, u, settle, hold));
                }
                if (cfg.IncludeDownBranch)
                {
                    foreach (double u in downLevels)
                    {
                        result.Add(new StaticCalibrationScheduleItem(stepIdx++, rep, "down", -1, u, settle, hold));
                    }
                }
            }

            return result;
        }

        public static double EstimateDurationSec(StaticCalibrationConfig cfg)
        {
            var sched = BuildSchedule(cfg);
            return sched.Sum(s => s.SettleSec + s.HoldSec);
        }

        private static List<double> BuildLevels(double uMin, double uMax, double step)
        {
            var levels = new List<double>();
            if (uMax - uMin < 1e-9)
            {
                levels.Add(uMin);
                return levels;
            }

            for (double u = uMin; u <= uMax + 1e-9; u += step)
            {
                levels.Add(Math.Round(Math.Min(u, uMax), 4));
            }
            // Ensure the max is always included even if the step doesn't divide evenly
            if (levels.Count == 0 || Math.Abs(levels[^1] - uMax) > 1e-6)
                levels.Add(uMax);

            return levels;
        }

        private void ExperimentLoop()
        {
            TimeBeginPeriod(1);
            bool pollingPaused = false;
            try
            {
                var snap = _motor.Snapshot();
                if (!snap.Connected)
                {
                    SetStatus(s => s with { Running = false, State = "error", Error = "STM32 motor link is not connected" });
                    return;
                }

                _motor.SetPollingPaused(true);
                pollingPaused = true;

                _activeMapping = ResolveActiveMapping(snap.HapticMapping);
                _log($"[static-cal] Active ESP32 mapping: V=[{_activeMapping.VMinV:F2}..{_activeMapping.VMaxV:F2}] V, F=[{_activeMapping.FThreshN:F2}..{_activeMapping.FRatedN:F2}] N");

                try
                {
                    _motor.ConfigureSpiAdcDirect(true, _cfg.SpiBusId, _cfg.SpiCsIdx, _cfg.SpiPeriodMs);
                }
                catch (Exception ex)
                {
                    _log($"[static-cal] SPI config warning: {ex.Message}");
                }

                RunStaircase();

                // Return all valves safely to 0% when finished
                VentAllChannels();

                string finalState = _cts.IsCancellationRequested ? "stopped" : "completed";
                SetStatus(s => s with
                {
                    Running = false,
                    State = finalState,
                    Progress01 = _cts.IsCancellationRequested ? s.Progress01 : 1.0
                });
                _log($"[static-cal] {finalState}: {_status.SampleCount} samples, {_status.ReadErrors} read errors");
            }
            catch (Exception ex)
            {
                VentAllChannels();
                SetStatus(s => s with { Running = false, State = "error", Error = ex.Message });
                _log($"[static-cal] Error: {ex.Message}");
            }
            finally
            {
                if (pollingPaused)
                    _motor.SetPollingPaused(false);
                _dbQueue.CompleteAdding();
                _dbThread?.Join(2000);
                TimeEndPeriod(1);
            }
        }

        private TueUsb.HapticMappingConfig ResolveActiveMapping(TueUsb.HapticMappingConfig? snapMapping)
        {
            if (_cfg.HapticMapping != null) return _cfg.HapticMapping;
            if (snapMapping != null) return snapMapping;
            try
            {
                long seqBefore = _motor.Snapshot().HapticMappingSeq;
                _motor.ReadHapticMapping();
                var deadline = DateTime.UtcNow.AddMilliseconds(350);
                while (DateTime.UtcNow < deadline)
                {
                    var s = _motor.Snapshot();
                    if (s.HapticMappingSeq != seqBefore && s.HapticMapping != null)
                        return s.HapticMapping;
                    Thread.Sleep(20);
                }
                return _motor.Snapshot().HapticMapping ?? TueUsb.HapticMappingConfig.Default;
            }
            catch
            {
                return TueUsb.HapticMappingConfig.Default;
            }
        }

        private byte PercentToWireByte(double uPct)
        {
            if (uPct <= 0.0) return 0;
            double fRated = Math.Clamp(_activeMapping.FRatedN, 0.5, 25.5);
            double forceN = Math.Clamp(uPct / 100.0 * fRated, 0.0, 25.5);
            return (byte)Math.Clamp((int)Math.Round(forceN * 10.0), 0, 255);
        }

        private void RunStaircase()
        {
            var schedule = BuildSchedule(_cfg);
            int totalSteps = schedule.Count;
            int measureCh = _cfg.ChannelIndex >= 0 && _cfg.ChannelIndex < 5 ? _cfg.ChannelIndex : 0;
            double sampleRate = Math.Clamp(_cfg.SampleRateHz, 5.0, 200.0);
            double dt = 1.0 / sampleRate;
            double totalExpectedSec = Math.Max(0.1, EstimateDurationSec(_cfg));

            SetStatus(s => s with { Running = true, State = "running", Error = "", TotalSteps = totalSteps });
            _log($"[static-cal] Started valve {_cfg.ValveLetter} ({totalSteps} steps, est {totalExpectedSec:F1} s, fs={sampleRate:F1} Hz) -> {_cfg.DbPath}");

            var globalSw = Stopwatch.StartNew();
            var rateSw = Stopwatch.StartNew();
            long totalSamples = 0;
            long readErrors = 0;
            long rateSamples = 0;
            double actualHz = 0.0;

            foreach (var item in schedule)
            {
                if (_cts.IsCancellationRequested) break;

                byte uByte = PercentToWireByte(item.UPct);
                double stepDur = item.SettleSec + item.HoldSec;
                double stepStartGlobal = globalSw.Elapsed.TotalSeconds;
                double nextTick = stepStartGlobal;

                var measureMv = new List<double>((int)(item.HoldSec * sampleRate) + 16);

                while (globalSw.Elapsed.TotalSeconds - stepStartGlobal < stepDur && !_cts.IsCancellationRequested)
                {
                    double tGlobal = globalSw.Elapsed.TotalSeconds;
                    double tStep = tGlobal - stepStartGlobal;
                    bool isSettling = tStep < item.SettleSec;

                    var sample = SendAndSample(measureCh, item, uByte, tGlobal, isSettling, ref totalSamples, ref readErrors);
                    if (sample != null && !isSettling)
                        measureMv.Add(sample.Mv[measureCh]);

                    rateSamples++;
                    if (rateSw.ElapsedMilliseconds >= 500)
                    {
                        actualHz = rateSamples / (rateSw.ElapsedMilliseconds / 1000.0);
                        rateSamples = 0;
                        rateSw.Restart();
                    }

                    double progress = Math.Clamp((stepStartGlobal + tStep) / totalExpectedSec, 0.0, 1.0);
                    SetStatus(s => s with
                    {
                        CurrentStep = item.StepIdx + 1,
                        CurrentUPct = item.UPct,
                        Progress01 = progress,
                        SampleCount = totalSamples,
                        ReadErrors = readErrors,
                        ActualRateHz = actualHz
                    });

                    nextTick += dt;
                    WaitForNextTick(globalSw, nextTick);
                }

                if (measureMv.Count > 0)
                {
                    double mean = measureMv.Average();
                    double sd = Math.Sqrt(measureMv.Sum(v => (v - mean) * (v - mean)) / Math.Max(1, measureMv.Count - 1));
                    var row = new CalibrationSummaryRow(
                        item.StepIdx, item.RepeatIdx, item.Direction, item.DirSign,
                        item.UPct, uByte, measureMv.Count, mean, sd);
                    lock (_lock) _summary.Add(row);
                    _summaryDirty = true;
                }
            }
        }

        private StaticCalibrationSample? SendAndSample(
            int activeCh,
            StaticCalibrationScheduleItem item,
            byte uByte,
            double tGlobal,
            bool isSettling,
            ref long totalSamples,
            ref long readErrors)
        {
            byte[] payload = new byte[8];
            byte inactiveByte = _cfg.ZeroInactiveChannels
                ? (byte)0
                : PercentToWireByte(item.UPct);
            for (int c = 0; c < 5; c++)
                payload[c] = c == activeCh ? uByte : inactiveByte;

            _motor.WriteFrame(_encoder.Encode(payload));

            ushort[] raw = new ushort[5];
            double[] mv = new double[5];
            bool readOk = false;
            try
            {
                var res = _motor.ReadSpiAdcChannelsDirect(_cfg.SpiCsIdx, 0.04);
                if (res.HasValue)
                {
                    HapticConstants.RemapAdcToValveOrder(res.Value.Channels, raw);
                    for (int c = 0; c < 5; c++)
                        mv[c] = raw[c] * _cfg.VrefMv / 4095.0;
                    readOk = true;
                }
                else
                {
                    readErrors++;
                }
            }
            catch
            {
                readErrors++;
            }

            totalSamples++;

            StaticCalibrationSample? sample = null;
            if (readOk)
            {
                sample = new StaticCalibrationSample(
                    tGlobal, item.StepIdx, item.RepeatIdx, item.Direction, item.DirSign,
                    isSettling, item.UPct, uByte, raw, mv);
                _dbQueue.Add(sample);
                lock (_lock)
                {
                    if (_liveRing.Count >= LiveCapacity)
                        _liveRing.RemoveAt(0);
                    _liveRing.Add(sample);
                }
            }

            return sample;
        }

        private static void WaitForNextTick(Stopwatch sw, double nextTickSec)
        {
            double remaining = nextTickSec - sw.Elapsed.TotalSeconds;
            if (remaining > 0.002)
                Thread.Sleep((int)((remaining - 0.001) * 1000.0));
            while (sw.Elapsed.TotalSeconds < nextTickSec)
                Thread.SpinWait(20);
        }

        private void VentAllChannels()
        {
            try
            {
                byte[] zero = new byte[8];
                _motor.WriteFrame(_encoder.Encode(zero));
            }
            catch (Exception ex)
            {
                _log($"[static-cal] Vent warning: {ex.Message}");
            }
        }

        private void InitDatabase()
        {
            using var conn = new SqliteConnection($"Data Source={_cfg.DbPath}");
            conn.Open();
            using var cmd = conn.CreateCommand();
            cmd.CommandText = @"
                PRAGMA journal_mode=WAL;
                PRAGMA synchronous=NORMAL;
                CREATE TABLE IF NOT EXISTS experiment_meta (
                    key TEXT PRIMARY KEY,
                    value TEXT
                );
                CREATE TABLE IF NOT EXISTS samples (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    t_s REAL NOT NULL,
                    step_idx INTEGER NOT NULL,
                    repeat_idx INTEGER NOT NULL,
                    direction TEXT NOT NULL,
                    dir_sign INTEGER NOT NULL,
                    is_settling INTEGER NOT NULL,
                    u_pct REAL NOT NULL,
                    u_byte INTEGER NOT NULL,
                    ch0_raw INTEGER NOT NULL,
                    ch1_raw INTEGER NOT NULL,
                    ch2_raw INTEGER NOT NULL,
                    ch3_raw INTEGER NOT NULL,
                    ch4_raw INTEGER NOT NULL,
                    ch0_mv REAL NOT NULL,
                    ch1_mv REAL NOT NULL,
                    ch2_mv REAL NOT NULL,
                    ch3_mv REAL NOT NULL,
                    ch4_mv REAL NOT NULL
                );
                CREATE TABLE IF NOT EXISTS calibration_summary (
                    step_idx INTEGER PRIMARY KEY,
                    repeat_idx INTEGER NOT NULL,
                    direction TEXT NOT NULL,
                    dir_sign INTEGER NOT NULL,
                    u_pct REAL NOT NULL,
                    u_byte INTEGER NOT NULL,
                    n_samples INTEGER NOT NULL,
                    mean_mv REAL NOT NULL,
                    std_mv REAL NOT NULL
                );";
            cmd.ExecuteNonQuery();

            var meta = new Dictionary<string, string>
            {
                ["created_iso"] = DateTime.UtcNow.ToString("O"),
                ["experiment"] = "static_calibration",
                ["channel_index"] = _cfg.ChannelIndex.ToString(CultureInfo.InvariantCulture),
                ["valve_letter"] = _cfg.ValveLetter,
                ["u_min_pct"] = _cfg.UMinPercent.ToString(CultureInfo.InvariantCulture),
                ["u_max_pct"] = _cfg.UMaxPercent.ToString(CultureInfo.InvariantCulture),
                ["step_pct"] = _cfg.StepPercent.ToString(CultureInfo.InvariantCulture),
                ["include_down_branch"] = _cfg.IncludeDownBranch ? "1" : "0",
                ["repeats"] = _cfg.Repeats.ToString(CultureInfo.InvariantCulture),
                ["settle_sec"] = _cfg.SettleSec.ToString(CultureInfo.InvariantCulture),
                ["hold_sec"] = _cfg.HoldSec.ToString(CultureInfo.InvariantCulture),
                ["sample_rate_hz"] = _cfg.SampleRateHz.ToString(CultureInfo.InvariantCulture),
                ["spi_bus_id"] = _cfg.SpiBusId.ToString(CultureInfo.InvariantCulture),
                ["spi_cs_idx"] = _cfg.SpiCsIdx.ToString(CultureInfo.InvariantCulture),
                ["spi_period_ms"] = _cfg.SpiPeriodMs.ToString(CultureInfo.InvariantCulture),
                ["vref_mv"] = _cfg.VrefMv.ToString(CultureInfo.InvariantCulture),
                ["zero_inactive_channels"] = _cfg.ZeroInactiveChannels ? "1" : "0",
                ["esp32_v_min"] = _activeMapping.VMinV.ToString(CultureInfo.InvariantCulture),
                ["esp32_v_max"] = _activeMapping.VMaxV.ToString(CultureInfo.InvariantCulture),
                ["esp32_f_thresh"] = _activeMapping.FThreshN.ToString(CultureInfo.InvariantCulture),
                ["esp32_f_rated"] = _activeMapping.FRatedN.ToString(CultureInfo.InvariantCulture)
            };

            using var tx = conn.BeginTransaction();
            foreach (var kv in meta)
            {
                using var ins = conn.CreateCommand();
                ins.Transaction = tx;
                ins.CommandText = "INSERT OR REPLACE INTO experiment_meta (key, value) VALUES ($k, $v)";
                ins.Parameters.AddWithValue("$k", kv.Key);
                ins.Parameters.AddWithValue("$v", kv.Value);
                ins.ExecuteNonQuery();
            }
            tx.Commit();
        }

        private void DbWriterLoop()
        {
            using var conn = new SqliteConnection($"Data Source={_cfg.DbPath}");
            conn.Open();

            using var ins = conn.CreateCommand();
            ins.CommandText = @"
                INSERT INTO samples
                (t_s, step_idx, repeat_idx, direction, dir_sign, is_settling, u_pct, u_byte,
                 ch0_raw, ch1_raw, ch2_raw, ch3_raw, ch4_raw,
                 ch0_mv, ch1_mv, ch2_mv, ch3_mv, ch4_mv)
                VALUES
                ($t, $st, $rep, $dir, $sign, $settle, $upct, $uby,
                 $r0, $r1, $r2, $r3, $r4,
                 $m0, $m1, $m2, $m3, $m4);";
            var pT = ins.Parameters.Add("$t", SqliteType.Real);
            var pSt = ins.Parameters.Add("$st", SqliteType.Integer);
            var pRep = ins.Parameters.Add("$rep", SqliteType.Integer);
            var pDir = ins.Parameters.Add("$dir", SqliteType.Text);
            var pSign = ins.Parameters.Add("$sign", SqliteType.Integer);
            var pSet = ins.Parameters.Add("$settle", SqliteType.Integer);
            var pUp = ins.Parameters.Add("$upct", SqliteType.Real);
            var pUb = ins.Parameters.Add("$uby", SqliteType.Integer);
            var pR = Enumerable.Range(0, 5).Select(i => ins.Parameters.Add($"$r{i}", SqliteType.Integer)).ToArray();
            var pM = Enumerable.Range(0, 5).Select(i => ins.Parameters.Add($"$m{i}", SqliteType.Real)).ToArray();

            var batch = new List<StaticCalibrationSample>(64);
            while (!_dbQueue.IsCompleted)
            {
                if (_dbQueue.TryTake(out var first, 50))
                {
                    batch.Add(first);
                    while (batch.Count < 64 && _dbQueue.TryTake(out var more))
                        batch.Add(more);

                    using var tx = conn.BeginTransaction();
                    ins.Transaction = tx;
                    foreach (var s in batch)
                    {
                        pT.Value = s.TimeSec;
                        pSt.Value = s.StepIdx;
                        pRep.Value = s.RepeatIdx;
                        pDir.Value = s.Direction;
                        pSign.Value = s.DirSign;
                        pSet.Value = s.IsSettling ? 1 : 0;
                        pUp.Value = s.UPct;
                        pUb.Value = (int)s.UByte;
                        for (int i = 0; i < 5; i++)
                        {
                            pR[i].Value = (int)s.Raw[i];
                            pM[i].Value = s.Mv[i];
                        }
                        ins.ExecuteNonQuery();
                    }
                    tx.Commit();
                    batch.Clear();
                }

                if (_summaryDirty)
                {
                    _summaryDirty = false;
                    FlushSummary(conn);
                }
            }

            if (_summaryDirty)
            {
                _summaryDirty = false;
                FlushSummary(conn);
            }
        }

        private void FlushSummary(SqliteConnection conn)
        {
            List<CalibrationSummaryRow> copy;
            lock (_lock) copy = new List<CalibrationSummaryRow>(_summary);
            if (copy.Count == 0) return;

            using var tx = conn.BeginTransaction();
            foreach (var p in copy)
            {
                using var cmd = conn.CreateCommand();
                cmd.Transaction = tx;
                cmd.CommandText = @"
                    INSERT OR REPLACE INTO calibration_summary
                    (step_idx, repeat_idx, direction, dir_sign, u_pct, u_byte, n_samples, mean_mv, std_mv)
                    VALUES ($idx, $rep, $dir, $sign, $upct, $uby, $n, $mean, $std);";
                cmd.Parameters.AddWithValue("$idx", p.StepIdx);
                cmd.Parameters.AddWithValue("$rep", p.RepeatIdx);
                cmd.Parameters.AddWithValue("$dir", p.Direction);
                cmd.Parameters.AddWithValue("$sign", p.DirSign);
                cmd.Parameters.AddWithValue("$upct", p.UPct);
                cmd.Parameters.AddWithValue("$uby", (int)p.UByte);
                cmd.Parameters.AddWithValue("$n", p.NSamples);
                cmd.Parameters.AddWithValue("$mean", p.MeanMv);
                cmd.Parameters.AddWithValue("$std", p.StdMv);
                cmd.ExecuteNonQuery();
            }
            tx.Commit();
        }

        private void SetStatus(Func<StaticCalibrationStatus, StaticCalibrationStatus> fn)
        {
            lock (_lock) _status = fn(_status);
        }

        public void Dispose()
        {
            Stop();
            _runThread?.Join(500);
            _dbThread?.Join(1000);
            _cts.Dispose();
            _dbQueue.Dispose();
        }
    }
}
