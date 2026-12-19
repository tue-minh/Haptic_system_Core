using System;
using System.Globalization;
using System.IO;
using System.IO.Ports;
using System.Linq;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Shapes;
using System.Windows.Threading;
using ControlGui.Core.Haptic;
using ControlGui.Core.Motor;
using ControlGui.Core.Paxini;
using ControlGui.Core.TueUsb;
using Microsoft.Win32;
using Path = System.IO.Path;

namespace ControlGui.Wpf.Windows
{
    /// <summary>
    /// Experiment 1a (static force–pressure): slow partial close and slow open of the gripper while the
    /// ESP32 valves follow the PaXini sensors; samples go to SQLite. No stepper, no motion schedule.
    /// </summary>
    public partial class GripperStaticForceWindow : Window
    {
        private const int HomingSpeed = 150;

        private readonly Func<MotorWorker?> _getMotor;
        private readonly Func<SensorLink?> _getLeft;
        private readonly Func<SensorLink?> _getRight;
        private readonly Action<string> _log;
        private readonly DispatcherTimer _uiTimer;

        private GripperTransitionRunner? _runner;
        private MotorWorker? _ownMotor;
        private Stm32HapticStreamer? _ownHapticStreamer;
        private SensorLink? _ownLeft;
        private SensorLink? _ownRight;
        private bool _uiReady = false;
        private bool _updatingServoUi = false;
        private bool _autoUpdatingDbPath = false;
        private bool _dbPathCustomized = false;

        private static readonly (string Name, string Desc, double PadX, double PadY)[] ChamberDefs =
        {
            ("A", "A · -Fx Distal Tip",   0.0, -1.0),
            ("B", "B ·  Fz Medial Mid",   0.0,  0.0),
            ("C", "C · +Fx Proximal Base", 0.0,  1.0),
            ("D", "D · -Fy Left Wall",    -1.0,  0.0),
            ("E", "E · +Fy Right Wall",    1.0,  0.0),
        };

        private static readonly Color[] ChamberColors =
        {
            Color.FromRgb(0xD3, 0x2F, 0x2F),
            Color.FromRgb(0xE6, 0x51, 0x00),
            Color.FromRgb(0x2E, 0x7D, 0x32),
            Color.FromRgb(0x15, 0x65, 0xC0),
            Color.FromRgb(0x6A, 0x1B, 0x9A),
        };

        private readonly TextBlock[] _valveReadouts = new TextBlock[5];
        private readonly HapticPayloadSynthesizer _previewSynth = new();
        private byte[] _lastHapticPayload = new byte[8];
        private double _activeRunVrefMv = 3300.0;

        public GripperStaticForceWindow(
            Func<MotorWorker?> getMotor,
            Func<SensorLink?> getLeft,
            Func<SensorLink?> getRight,
            Action<string>? log = null)
        {
            _getMotor = getMotor;
            _getLeft = getLeft;
            _getRight = getRight;
            _log = log ?? (_ => { });
            InitializeComponent();
            _uiReady = true;

            BuildValveReadoutRows();

            PanelMapping.ApplyRequested += (vMin, vMax, fThresh, fRated, saveEeprom) =>
                ResolveMotor()?.SetHapticMapping(vMin, vMax, fThresh, fRated, saveEeprom);
            PanelMapping.ReadRequested += () => ResolveMotor()?.ReadHapticMapping();
            PanelMapping.MappingChanged += _ => DrawHapticValveMap(_lastHapticPayload, PanelMapping.CurrentConfig);

            PanelAdc.ApplyRequested += (enable, busId, csIdx, periodMs) =>
                ResolveMotor()?.ConfigureSpiAdc(enable, busId, csIdx, periodMs);
            PanelAdc.ReadRequested += () => ResolveMotor()?.ReadSpiAdc();

            TxtDbPath.Text = Path.Combine("recordings", BuildDefaultDbFileName());

            RefreshComPorts();

            _uiTimer = new DispatcherTimer { Interval = TimeSpan.FromMilliseconds(50) };
            _uiTimer.Tick += OnUiTick;
            _uiTimer.Start();

            Closing += (_, _) =>
            {
                _uiTimer.Stop();
                _runner?.Stop();
                _runner?.Dispose();
                _runner = null;
                DisposeOwnConnections();
            };
        }

        private MotorWorker? ResolveMotor()
        {
            var motor = _getMotor?.Invoke();
            if (motor != null && motor.Snapshot().Connected) return motor;
            return _ownMotor;
        }

        private SensorLink? ActiveLink(Func<SensorLink?> getExternal, SensorLink? own)
        {
            var external = getExternal();
            if (external != null && external.IsActive()) return external;
            if (own != null && own.IsActive()) return own;
            return external ?? own;
        }

        private SensorReading? ResolveLeft()
        {
            var link = ActiveLink(_getLeft, _ownLeft);
            return link != null && link.IsActive() ? link.Reading : null;
        }

        private SensorReading? ResolveRight()
        {
            var link = ActiveLink(_getRight, _ownRight);
            return link != null && link.IsActive() ? link.Reading : null;
        }

        // ------------------------------------------------------------------
        // Connections
        // ------------------------------------------------------------------

        private static void FillPortCombo(ComboBox combo)
        {
            string? previous = combo.SelectedItem as string;
            combo.Items.Clear();

            var ports = SerialPort.GetPortNames()
                .OrderBy(p => p, StringComparer.OrdinalIgnoreCase)
                .ToList();
            foreach (var port in ports) combo.Items.Add(port);
            combo.Items.Add("MOCK_PORT");

            if (!string.IsNullOrEmpty(previous) && combo.Items.Contains(previous))
                combo.SelectedItem = previous;
            else if (ports.Count > 0)
                combo.SelectedIndex = 0;
            else
                combo.SelectedIndex = combo.Items.Count - 1;
        }

        private void RefreshComPorts()
        {
            FillPortCombo(CboMotorPort);
            FillPortCombo(CboLeftPort);
            FillPortCombo(CboRightPort);
        }

        private void OnRefreshPortsClick(object sender, RoutedEventArgs e) => RefreshComPorts();

        private void SyncOwnHapticStreamer(bool want)
        {
            if (want && _ownHapticStreamer == null && _ownMotor != null)
            {
                _ownHapticStreamer = new Stm32HapticStreamer(
                    writer: bytes => _ownMotor?.WriteFrame(bytes) ?? 0,
                    log: _log);
                _ownHapticStreamer.Start();
            }
            else if (!want && _ownHapticStreamer != null)
            {
                _ownHapticStreamer.Stop();
                _ownHapticStreamer.Dispose();
                _ownHapticStreamer = null;
            }
        }

        private void OnMotorConnectClick(object sender, RoutedEventArgs e)
        {
            if (_ownMotor != null)
            {
                _runner?.Stop();
                SyncOwnHapticStreamer(false);
                _ownMotor.Shutdown();
                _ownMotor.Dispose();
                _ownMotor = null;
                BtnMotorConnect.Content = "Connect";
                return;
            }

            string? port = CboMotorPort.SelectedItem as string;
            if (string.IsNullOrWhiteSpace(port))
            {
                MessageBox.Show(this, "Select the STM32 COM port first.", "COM Port",
                    MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            _ownMotor = new MotorWorker(port, 1_000_000, _log, pollHz: 15.0);
            _ownMotor.Start();
            BtnMotorConnect.Content = "Disconnect";
        }

        private void OnLeftConnectClick(object sender, RoutedEventArgs e)
        {
            if (_ownLeft != null)
            {
                _ownLeft.Disconnect();
                _ownLeft.Dispose();
                _ownLeft = null;
                BtnLeftConnect.Content = "Connect";
                return;
            }

            string? port = CboLeftPort.SelectedItem as string;
            if (string.IsNullOrWhiteSpace(port))
            {
                MessageBox.Show(this, "Select the left PaXini COM port first.", "COM Port",
                    MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            _ownLeft = new SensorLink("L", port, _log);
            _ownLeft.Connect();
            BtnLeftConnect.Content = "Disconnect";
        }

        private void OnRightConnectClick(object sender, RoutedEventArgs e)
        {
            if (_ownRight != null)
            {
                _ownRight.Disconnect();
                _ownRight.Dispose();
                _ownRight = null;
                BtnRightConnect.Content = "Connect";
                return;
            }

            string? port = CboRightPort.SelectedItem as string;
            if (string.IsNullOrWhiteSpace(port))
            {
                MessageBox.Show(this, "Select the right PaXini COM port first.", "COM Port",
                    MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            _ownRight = new SensorLink("R", port, _log);
            _ownRight.Connect();
            BtnRightConnect.Content = "Disconnect";
        }

        private void DisposeOwnConnections()
        {
            SyncOwnHapticStreamer(false);
            if (_ownMotor != null)
            {
                _ownMotor.Shutdown();
                _ownMotor.Dispose();
                _ownMotor = null;
            }
            if (_ownLeft != null)
            {
                _ownLeft.Disconnect();
                _ownLeft.Dispose();
                _ownLeft = null;
            }
            if (_ownRight != null)
            {
                _ownRight.Disconnect();
                _ownRight.Dispose();
                _ownRight = null;
            }
        }

        private void OnBrowseDb(object sender, RoutedEventArgs e)
        {
            var dlg = new SaveFileDialog
            {
                Filter = "SQLite Database (*.db)|*.db|All files (*.*)|*.*",
                FileName = Path.GetFileName(TxtDbPath.Text),
                InitialDirectory = Path.GetDirectoryName(Path.GetFullPath(TxtDbPath.Text)) ?? ""
            };
            if (dlg.ShowDialog(this) == true)
            {
                _dbPathCustomized = true;
                TxtDbPath.Text = dlg.FileName;
            }
        }

        // ------------------------------------------------------------------
        // Start / stop, manual gripper moves
        // ------------------------------------------------------------------

        private void OnStartClick(object sender, RoutedEventArgs e)
        {
            var motor = ResolveMotor();
            if (motor == null)
            {
                MessageBox.Show(this, "STM32 motor/USB link is not connected.", "Not Connected",
                    MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            if (!motor.Snapshot().ServoOnline)
            {
                MessageBox.Show(this, "The gripper servo is offline. Connect the STM32 link and wait for the servo handshake (or ping it).",
                    "Servo Offline", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            if (!TryParseConfig(out var cfg, out string err))
            {
                MessageBox.Show(this, err, "Invalid Parameters", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            if (File.Exists(Path.GetFullPath(cfg.DbPath)))
            {
                string fresh = Path.Combine(
                    Path.GetDirectoryName(cfg.DbPath) is { Length: > 0 } dir ? dir : "recordings",
                    BuildDefaultDbFileName());
                _autoUpdatingDbPath = true;
                TxtDbPath.Text = fresh;
                _autoUpdatingDbPath = false;
                cfg = cfg with { DbPath = fresh };
            }

            if (Math.Min(cfg.Speed, cfg.ResolvedOpenSpeed) < MotorConstants.GripperSpeedMin)
                _log($"[gripper-static-fp] Warning: MotorWorker clamps servo speed to {MotorConstants.GripperSpeedMin}..{MotorConstants.GripperSpeedMax} steps/s; requested {cfg.Speed}/{cfg.ResolvedOpenSpeed}.");

            // Pause idle haptic streamer while the runner owns valve synthesis/streaming
            SyncOwnHapticStreamer(false);

            _runner?.Stop();
            _runner?.Dispose();
            _activeRunVrefMv = cfg.VrefMv;
            _runner = new GripperTransitionRunner(motor, cfg, ResolveLeft, ResolveRight, _log);
            _runner.Start();

            BtnStart.IsEnabled = false;
            BtnStop.IsEnabled = true;
            TxtOnsets.Text = "Transitions: waiting for the closing phase...";
            TxtDbInfo.Text = cfg.DbPath;
        }

        private void OnStopClick(object sender, RoutedEventArgs e)
        {
            _runner?.Stop();
            BtnStop.IsEnabled = false;
        }

        private void OnGoOpenClick(object sender, RoutedEventArgs e) =>
            MoveGripper(TxtOpenPos.Text, TxtOpenSpeed.Text, TxtOpenAccel.Text);

        private void OnGoCloseClick(object sender, RoutedEventArgs e) =>
            MoveGripper(TxtClosePos.Text, TxtCloseSpeed.Text, TxtCloseAccel.Text);

        private void MoveGripper(string pos, string speed, string accel)
        {
            if (int.TryParse(pos, out int p) && int.TryParse(speed, out int s) && int.TryParse(accel, out int a))
                ResolveMotor()?.ServoMoveDirect(p, s, a);
        }

        private void OnUseCurOpenClick(object sender, RoutedEventArgs e) => CopyLiveServoPos(TxtOpenPos);

        private void OnUseCurCloseClick(object sender, RoutedEventArgs e) => CopyLiveServoPos(TxtClosePos);

        private void CopyLiveServoPos(TextBox target)
        {
            if (ResolveMotor()?.Snapshot() is { Connected: true, ServoOnline: true } ms)
                target.Text = ms.ServoPos.ToString();
        }

        private bool IsStaircase => (CboRampMode?.SelectedItem as ComboBoxItem)?.Tag?.ToString() == "staircase";

        private void OnRampModeChanged(object sender, SelectionChangedEventArgs e)
        {
            if (!_uiReady) return;
            TxtStairSteps.IsEnabled = TxtStepHoldSec.IsEnabled = TxtStepSettleSec.IsEnabled = IsStaircase;
        }

        private byte GetServoId() =>
            byte.TryParse(TxtServoId?.Text, out var id) && id > 0 ? id : MotorConstants.DefaultServoId;

        private void OnServoIdTextChanged(object sender, TextChangedEventArgs e)
        {
            if (!_uiReady || _updatingServoUi) return;
            if (byte.TryParse(TxtServoId?.Text, out var id) && id > 0)
                ResolveMotor()?.SetServoId(id);
        }

        private void OnScanServoClick(object sender, RoutedEventArgs e) => ResolveMotor()?.ScanServo();

        private void OnPingServoClick(object sender, RoutedEventArgs e) => ResolveMotor()?.PingServo(GetServoId());

        private void OnPingEsp32Click(object sender, RoutedEventArgs e) => ResolveMotor()?.PingHaptic(0x5A);

        // ------------------------------------------------------------------
        // DB naming
        // ------------------------------------------------------------------

        private string GetSelectedChamber() =>
            (CboChamber?.SelectedItem as ComboBoxItem)?.Tag?.ToString() ?? "Auto";

        private int GetRepeatIndex() =>
            int.TryParse(TxtRepeat?.Text, out int n) && n > 0 ? n : 1;

        private string BuildDefaultDbFileName() =>
            $"exp1a_static_fp_{GetSelectedChamber()}_rep{GetRepeatIndex()}_{DateTime.Now:yyyyMMdd_HHmmss}.db";

        /// <summary>
        /// Auto-regenerates the DB filename from chamber/repeat when the user has not
        /// manually browsed to or typed a custom path.
        /// </summary>
        private void RefreshAutoDbPath()
        {
            if (!_uiReady || TxtDbPath == null || _dbPathCustomized) return;
            _autoUpdatingDbPath = true;
            TxtDbPath.Text = Path.Combine(
                Path.GetDirectoryName(TxtDbPath.Text) is { Length: > 0 } dir ? dir : "recordings",
                BuildDefaultDbFileName());
            _autoUpdatingDbPath = false;
        }

        private void OnChamberChanged(object sender, SelectionChangedEventArgs e) => RefreshAutoDbPath();

        private void OnRepeatOrChamberChanged(object sender, TextChangedEventArgs e) => RefreshAutoDbPath();

        private void OnDbPathTextChanged(object sender, TextChangedEventArgs e)
        {
            if (!_uiReady || _autoUpdatingDbPath) return;
            // Any user edit marks the path as custom so we stop auto-regenerating it.
            _dbPathCustomized = true;
        }

        // ------------------------------------------------------------------
        // Config
        // ------------------------------------------------------------------

        private bool TryParseConfig(out GripperTransitionConfig cfg, out string error)
        {
            cfg = new GripperTransitionConfig();
            error = "";

            static bool Num(string? t, out double v) =>
                double.TryParse(t, NumberStyles.Float, CultureInfo.InvariantCulture, out v) && double.IsFinite(v);

            if (!int.TryParse(TxtOpenPos.Text, out int openPos) || !int.TryParse(TxtClosePos.Text, out int closePos))
            {
                error = "Open / partial close positions must be integer servo steps.";
                return false;
            }
            openPos = Math.Clamp(openPos, MotorConstants.GripperPosMin, MotorConstants.GripperPosMax - 1);
            closePos = Math.Clamp(closePos, MotorConstants.GripperPosMin + 1, MotorConstants.GripperPosMax);
            if (closePos <= openPos)
            {
                error = "Partial close position must be greater than the open position.";
                return false;
            }

            if (!int.TryParse(TxtCloseSpeed.Text, out int closeSpeed) || closeSpeed < 1 ||
                !int.TryParse(TxtOpenSpeed.Text, out int openSpeed) || openSpeed < 1)
            {
                error = "Close / open speed must be integers >= 1 steps/s.";
                return false;
            }
            if (!int.TryParse(TxtCloseAccel.Text, out int closeAccel) || closeAccel < 1 ||
                !int.TryParse(TxtOpenAccel.Text, out int openAccel) || openAccel < 1)
            {
                error = "Close / open acceleration must be integers >= 1.";
                return false;
            }
            if (!Num(TxtSettleSec.Text, out double settleSec) || settleSec < 0 ||
                !Num(TxtHoldSec.Text, out double holdSec) || holdSec < 0)
            {
                error = "Settle open / hold close must be numbers >= 0 s.";
                return false;
            }
            if (!int.TryParse(TxtCycles.Text, out int cycles) || cycles < 1)
            {
                error = "Cycles must be an integer >= 1.";
                return false;
            }

            int stairSteps = 8;
            double stepHoldSec = 2.5, stepSettleSec = 1.0;
            if (IsStaircase &&
                (!int.TryParse(TxtStairSteps.Text, out stairSteps) || stairSteps < 2 ||
                 !Num(TxtStepHoldSec.Text, out stepHoldSec) || stepHoldSec < 0 ||
                 !Num(TxtStepSettleSec.Text, out stepSettleSec) || stepSettleSec < 0))
            {
                error = "Staircase needs Steps >= 2 and Hold/step, Settle/step >= 0 s.";
                return false;
            }

            double? maxForce = null;
            if (ChkMaxForce.IsChecked == true)
            {
                if (!Num(TxtMaxForce.Text, out double f) || f <= 0)
                {
                    error = "Max force stop must be a number > 0 N.";
                    return false;
                }
                maxForce = f;
            }

            if (!Num(TxtRateHz.Text, out double rateHz) || rateHz < 5 || rateHz > 200)
            {
                error = "Sample rate must be 5..200 Hz.";
                return false;
            }
            if (!Num(TxtVref.Text, out double vref) || vref <= 0)
            {
                error = "ADC Vref must be > 0 mV.";
                return false;
            }

            string dbPath = TxtDbPath.Text.Trim();
            if (string.IsNullOrEmpty(dbPath))
            {
                dbPath = Path.Combine("recordings", BuildDefaultDbFileName());
                TxtDbPath.Text = dbPath;
            }

            cfg = new GripperTransitionConfig
            {
                OpenPos = openPos,
                ClosePos = closePos,
                Speed = closeSpeed,
                Accel = closeAccel,
                OpenSpeed = openSpeed,
                OpenAccel = openAccel,
                InitOpenSpeed = HomingSpeed,
                AllowGripStall = false,
                MaxForceStopN = maxForce,
                Cycles = cycles,
                UseStaircase = IsStaircase,
                StaircaseSteps = stairSteps,
                StepHoldSec = stepHoldSec,
                StepSettleSec = stepSettleSec,
                SettleOpenSec = settleSec,
                HoldCloseSec = holdSec,
                ReleaseAtEnd = true,
                SampleRateHz = rateHz,
                SpiCsIdx = Convert.ToByte(((ComboBoxItem)CboSpiCs.SelectedItem).Tag),
                VrefMv = vref,
                DbPath = dbPath,
                ChamberTag = GetSelectedChamber(),
                RepeatIndex = GetRepeatIndex(),
                HapticMapping = PanelMapping.CurrentConfig
            };
            return true;
        }

        // ------------------------------------------------------------------
        // UI refresh
        // ------------------------------------------------------------------

        private void OnUiTick(object? sender, EventArgs e)
        {
            var external = _getMotor();
            bool externalConnected = external != null && external.Snapshot().Connected;

            BtnMotorConnect.IsEnabled = !externalConnected;
            BtnMotorConnect.Content = !externalConnected && _ownMotor != null ? "Disconnect" : "Connect";

            var motor = ResolveMotor();
            var motorSnap = motor?.Snapshot();
            bool motorConnected = motorSnap != null && motorSnap.Connected;
            bool runnerActive = _runner != null && _runner.GetStatus().Running;

            if (motorConnected)
            {
                var ms = motorSnap!;
                string where = externalConnected ? "main window" : "this window";
                TxtComStatus.Text = $"STM32: connected ({motor!.Port}, via {where})";
                TxtComStatus.Foreground = Brushes.ForestGreen;

                bool scanning = ms.ServoScanning;
                BtnScanServo.IsEnabled = !scanning;
                BtnPingServo.IsEnabled = !scanning;
                BtnScanServo.Content = scanning ? "Scanning..." : "Scan ID";
                TxtServoStatus.Text = ms.ServoStatusMsg;
                TxtServoStatus.Foreground = ms.ServoOnline
                    ? Brushes.ForestGreen
                    : (scanning ? Brushes.DarkOrange : Brushes.Crimson);

                if (TxtServoId != null && !TxtServoId.IsFocused && ms.ServoOnline && ms.ServoId > 0)
                {
                    string idStr = ms.ServoId.ToString();
                    if (TxtServoId.Text != idStr)
                    {
                        _updatingServoUi = true;
                        TxtServoId.Text = idStr;
                        _updatingServoUi = false;
                    }
                }

                if (_runner == null && ms.ServoOnline)
                {
                    TxtLivePos.Text = ms.ServoPos.ToString();
                    TxtLiveLoad.Text = $"{ms.ServoLoadPct:F1}";
                }
            }
            else if (_ownMotor != null)
            {
                var ms = _ownMotor.Snapshot();
                TxtComStatus.Text = string.IsNullOrEmpty(ms.Error)
                    ? $"STM32: connecting to {_ownMotor.Port}..."
                    : $"STM32: error — {ms.Error}";
                TxtComStatus.Foreground = string.IsNullOrEmpty(ms.Error) ? Brushes.DarkOrange : Brushes.Crimson;
            }
            else
            {
                TxtComStatus.Text = "STM32: not connected — pick a port above and click Connect";
                TxtComStatus.Foreground = Brushes.Gray;
            }

            if (!motorConnected)
            {
                BtnScanServo.IsEnabled = false;
                BtnPingServo.IsEnabled = false;
                TxtServoStatus.Text = "Offline";
                TxtServoStatus.Foreground = Brushes.Gray;
            }
            BtnGoOpen.IsEnabled = BtnGoClose.IsEnabled = motorSnap is { Connected: true, ServoOnline: true } && !runnerActive;

            BtnPingEsp32.IsEnabled = motorConnected;
            PanelMapping.UpdateFromMotor(motorConnected ? motorSnap : null);
            if (motorSnap != null)
            {
                if (motorSnap.HapticPingPending)
                {
                    TxtEsp32Ping.Text = "ESP32 ping: waiting...";
                    TxtEsp32Ping.Foreground = Brushes.Gray;
                }
                else if (!string.IsNullOrEmpty(motorSnap.HapticPing))
                {
                    TxtEsp32Ping.Text = motorSnap.HapticPing;
                    TxtEsp32Ping.Foreground = motorSnap.HapticPingOk ? Brushes.ForestGreen : Brushes.Crimson;
                }
            }

            var externalL = _getLeft();
            var externalR = _getRight();
            BtnLeftConnect.IsEnabled = externalL == null || !externalL.IsActive();
            BtnRightConnect.IsEnabled = externalR == null || !externalR.IsActive();
            if (!BtnLeftConnect.IsEnabled) BtnLeftConnect.Content = "Connect";
            if (!BtnRightConnect.IsEnabled) BtnRightConnect.Content = "Connect";

            var linkL = ActiveLink(_getLeft, _ownLeft);
            var linkR = ActiveLink(_getRight, _ownRight);
            string L = linkL == null ? "off" : (linkL.IsActive() ? $"{linkL.Port} {linkL.RateHz:F0} Hz" : linkL.State);
            string R = linkR == null ? "off" : (linkR.IsActive() ? $"{linkR.Port} {linkR.RateHz:F0} Hz" : linkR.State);
            TxtSensorStatus.Text = $"PaXini sensors: L={L}, R={R}";

            // Live ESP32 valve streaming while idle; the runner takes over while running.
            SyncOwnHapticStreamer(!externalConnected && motorConnected && !runnerActive);
            _ownHapticStreamer?.UpdateSensors(ResolveLeft(), ResolveRight());

            UpdateRightColumn(motorSnap, motorConnected);

            if (_runner == null) return;

            var st = _runner.GetStatus();
            ProgRun.IsIndeterminate = st.Running;
            if (!st.Running)
            {
                ProgRun.Value = st.State == "completed" ? 1.0 : 0.0;
                BtnStart.IsEnabled = true;
                BtnStop.IsEnabled = false;
            }

            TxtStatus.Text =
                $"State: {st.State} | Phase: {st.Phase} ({st.PhaseTimeSec:F2} s) | Elapsed: {st.ElapsedSec:F1} s\n" +
                $"Samples: {st.SampleCount} | Rate: {st.ActualRateHz:F1} Hz | Read errors: {st.ReadErrors}" +
                (string.IsNullOrEmpty(st.Error) ? "" : $"\nError: {st.Error}");

            TxtDbInfo.Text = st.DbPath;

            var onsets = _runner.GetOnsets();
            if (onsets != null)
                TxtOnsets.Text = "Transitions: " + onsets.Describe();
            else if (st.LeftOnsetSec.HasValue || st.RightOnsetSec.HasValue || st.ValveOnsetSec.HasValue)
                TxtOnsets.Text = $"Transitions: L {st.LeftOnsetSec:F2} s | R {st.RightOnsetSec:F2} s | valve {st.ValveOnsetSec:F2} s";

            var live = _runner.GetLiveSamples(1);
            if (live.Count > 0)
            {
                var s = live[^1];
                TxtLivePos.Text = s.ServoPos.ToString();
                TxtLiveLoad.Text = double.IsNaN(s.ServoLoadPct) ? "---" : $"{s.ServoLoadPct:F1}";
                TxtLiveLF.Text = s.Left != null ? $"{s.Left.FMag:F2}" : "---";
                TxtLiveLFz.Text = s.Left != null ? $"{s.Left.Fz:F2}" : "---";
                TxtLiveRF.Text = s.Right != null ? $"{s.Right.FMag:F2}" : "---";
                TxtLiveRFz.Text = s.Right != null ? $"{s.Right.Fz:F2}" : "---";
                TxtLiveValve.Text = $"{s.AdcMv.Where(v => !double.IsNaN(v)).DefaultIfEmpty(0).Max():F0}";
            }
        }

        // ------------------------------------------------------------------
        // Right column: taxel maps, haptic valve position map, ADC level bars
        // ------------------------------------------------------------------

        private void BuildValveReadoutRows()
        {
            for (int i = 0; i < 5; i++)
            {
                var grid = new Grid { Margin = new Thickness(0, 1, 0, 1) };
                grid.ColumnDefinitions.Add(new ColumnDefinition { Width = new GridLength(1, GridUnitType.Star) });
                grid.ColumnDefinitions.Add(new ColumnDefinition { Width = GridLength.Auto });

                var lblName = new TextBlock
                {
                    Text = ChamberDefs[i].Desc,
                    Foreground = new SolidColorBrush(ChamberColors[i]),
                    FontWeight = FontWeights.SemiBold,
                    FontSize = 11,
                    VerticalAlignment = VerticalAlignment.Center,
                    TextTrimming = TextTrimming.CharacterEllipsis
                };
                var lblVal = new TextBlock
                {
                    Text = "F:  0.0 N | Byte:   0 | DAC: 0.00 V",
                    FontFamily = new FontFamily("Consolas"),
                    FontSize = 10.5,
                    Foreground = new SolidColorBrush(Color.FromRgb(0x42, 0x42, 0x42)),
                    VerticalAlignment = VerticalAlignment.Center,
                    Margin = new Thickness(6, 0, 0, 0)
                };

                Grid.SetColumn(lblName, 0);
                Grid.SetColumn(lblVal, 1);
                grid.Children.Add(lblName);
                grid.Children.Add(lblVal);

                _valveReadouts[i] = lblVal;
                PanelValveReadouts.Children.Add(grid);
            }
        }

        private void UpdateRightColumn(MotorSnapshot? motorSnap, bool motorConnected)
        {
            GripperTransitionStatus? runStatus = _runner?.GetStatus();
            bool running = runStatus is { Running: true };
            GripperTransitionSample? live = running ? _runner!.GetLiveSamples(1).LastOrDefault() : null;

            var left = live != null ? live.Left : ResolveLeft();
            var right = live != null ? live.Right : ResolveRight();
            ViewTaxelMap.Update(left, right);

            byte[] payload;
            string wire;
            if (live?.CmdBytes is { Length: >= 5 } cmd)
            {
                payload = new byte[8];
                Array.Copy(cmd, payload, 5);
                if (left != null && left.Fz > _previewSynth.ForceThresh) payload[6] |= HapticConstants.FlagLeftContact;
                if (right != null && right.Fz > _previewSynth.ForceThresh) payload[6] |= HapticConstants.FlagRightContact;
                wire = "Payload 0x300: " + BitConverter.ToString(payload).Replace("-", " ");
            }
            else if (_ownHapticStreamer?.GetSnapshot() is { Valves.Length: >= 5 } snapshot)
            {
                payload = new byte[8];
                for (int i = 0; i < 5; i++) payload[i] = snapshot.Valves[i].Raw;
                payload[6] = snapshot.Flags;
                wire = "Wire 0x300: " + snapshot.FrameHex;
            }
            else
            {
                payload = _previewSynth.Synthesize(left, right);
                wire = "Payload 0x300: " + BitConverter.ToString(payload).Replace("-", " ");
            }

            var mapCfg = PanelMapping.CurrentConfig;
            for (int i = 0; i < 5; i++)
            {
                double forceN = payload[i] * HapticConstants.ForceLsbN;
                double dacV = mapCfg.ComputeVoltage(forceN);
                _valveReadouts[i].Text = $"F: {forceN,4:F1} N | Byte: {payload[i],3} | DAC: {dacV:F2} V";
            }
            TxtHapticWire.Text = wire;
            DrawHapticValveMap(payload, mapCfg);

            if (live != null && runStatus != null)
                PanelAdc.UpdateLive(live.AdcRaw, _activeRunVrefMv, runStatus.ActualRateHz, runStatus.SampleCount, runStatus.ReadErrors);
            else if (motorConnected)
                PanelAdc.Update(motorSnap);
            else
                PanelAdc.Clear();
        }

        private void OnHapticMapSizeChanged(object sender, SizeChangedEventArgs e) =>
            DrawHapticValveMap(_lastHapticPayload, PanelMapping.CurrentConfig);

        private void DrawHapticValveMap(byte[] payload, HapticMappingConfig mapCfg)
        {
            _lastHapticPayload = payload;
            if (CanvasHapticMap == null || CanvasHapticMap.ActualWidth < 40 || CanvasHapticMap.ActualHeight < 40) return;
            CanvasHapticMap.Children.Clear();

            double w = CanvasHapticMap.ActualWidth;
            double h = CanvasHapticMap.ActualHeight;
            double cx = w / 2.0;
            double cy = h / 2.0;
            double r = Math.Max(20.0, Math.Min(w, h) * 0.38);

            // Outer boundary circle (max 25.5 N)
            var outer = new Ellipse
            {
                Width = r * 2,
                Height = r * 2,
                Stroke = new SolidColorBrush(Color.FromRgb(0xBD, 0xBD, 0xBD)),
                StrokeThickness = 1.2,
                Fill = new SolidColorBrush(Color.FromArgb(14, 0x90, 0xCA, 0xF9))
            };
            Canvas.SetLeft(outer, cx - r);
            Canvas.SetTop(outer, cy - r);
            CanvasHapticMap.Children.Add(outer);

            // Half-scale ring (12.75 N)
            var inner = new Ellipse
            {
                Width = r,
                Height = r,
                Stroke = new SolidColorBrush(Color.FromRgb(0xE0, 0xE0, 0xE0)),
                StrokeThickness = 1.0,
                StrokeDashArray = new DoubleCollection { 3, 3 }
            };
            Canvas.SetLeft(inner, cx - r / 2.0);
            Canvas.SetTop(inner, cy - r / 2.0);
            CanvasHapticMap.Children.Add(inner);

            // Crosshair axes
            var axisStroke = new SolidColorBrush(Color.FromRgb(0xE0, 0xE0, 0xE0));
            CanvasHapticMap.Children.Add(new Line { X1 = cx - r, Y1 = cy, X2 = cx + r, Y2 = cy, Stroke = axisStroke, StrokeThickness = 1 });
            CanvasHapticMap.Children.Add(new Line { X1 = cx, Y1 = cy - r, X2 = cx, Y2 = cy + r, Stroke = axisStroke, StrokeThickness = 1 });

            // 5 chamber circles: A(top), B(center), C(bottom), D(left), E(right)
            double chamberOffset = r * 0.72;
            for (int i = 0; i < 5; i++)
            {
                double px = cx + ChamberDefs[i].PadX * chamberOffset;
                double py = cy + ChamberDefs[i].PadY * chamberOffset;
                double forceN = payload[i] * HapticConstants.ForceLsbN;
                double dacV = mapCfg.ComputeVoltage(forceN);
                double spanV = Math.Max(0.05, mapCfg.VMaxV - mapCfg.VMinV);
                double norm = dacV > 0 ? Math.Clamp((dacV - mapCfg.VMinV) / spanV * 0.8 + 0.2, 0.0, 1.0) : 0.0;

                double cr = 13.0 + norm * 8.0;
                Color baseCol = ChamberColors[i];
                byte alpha = (byte)(30 + norm * 195);

                var circle = new Ellipse
                {
                    Width = cr * 2,
                    Height = cr * 2,
                    Fill = new SolidColorBrush(Color.FromArgb(alpha, baseCol.R, baseCol.G, baseCol.B)),
                    Stroke = new SolidColorBrush(baseCol),
                    StrokeThickness = norm > 0 ? 2.0 : 1.0
                };
                Canvas.SetLeft(circle, px - cr);
                Canvas.SetTop(circle, py - cr);
                CanvasHapticMap.Children.Add(circle);

                var lbl = new TextBlock
                {
                    Text = ChamberDefs[i].Name,
                    FontWeight = FontWeights.Bold,
                    FontSize = 11,
                    Foreground = norm > 0.55 ? Brushes.White : new SolidColorBrush(baseCol)
                };
                Canvas.SetLeft(lbl, px - 4);
                Canvas.SetTop(lbl, py - 8);
                CanvasHapticMap.Children.Add(lbl);
            }

            // Net shear vector: horizontal = Fy (E right, D left), vertical = Fx (C down, A up)
            double fx = (payload[2] - payload[0]) * HapticConstants.ForceLsbN;
            double fy = (payload[4] - payload[3]) * HapticConstants.ForceLsbN;
            double hx = cx + Math.Clamp(fy / HapticConstants.MaxForceN, -1.0, 1.0) * r;
            double hy = cy + Math.Clamp(fx / HapticConstants.MaxForceN, -1.0, 1.0) * r;
            var shearBrush = new SolidColorBrush(Color.FromRgb(0x21, 0x21, 0x21));

            CanvasHapticMap.Children.Add(new Line
            {
                X1 = cx, Y1 = cy, X2 = hx, Y2 = hy,
                Stroke = shearBrush,
                StrokeThickness = 2.2
            });

            double len = Math.Sqrt((hx - cx) * (hx - cx) + (hy - cy) * (hy - cy));
            if (len > 6.0)
            {
                double ux = (hx - cx) / len, uy = (hy - cy) / len;
                CanvasHapticMap.Children.Add(new Polygon
                {
                    Fill = shearBrush,
                    Points = new PointCollection
                    {
                        new Point(hx, hy),
                        new Point(hx - ux * 9 - uy * 4.5, hy - uy * 9 + ux * 4.5),
                        new Point(hx - ux * 9 + uy * 4.5, hy - uy * 9 - ux * 4.5)
                    }
                });
            }
        }
    }
}
