using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.ComponentModel;
using System.Globalization;
using System.IO;
using System.IO.Ports;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Text.Json;
using System.Text.Json.Serialization;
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
    public partial class GripperTransitionWindow : Window
    {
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

        public ObservableCollection<ScheduleStepVm> ScheduleSteps { get; } = new();

        private static readonly JsonSerializerOptions ScheduleJsonOptions = new()
        {
            WriteIndented = true,
            Converters = { new JsonStringEnumConverter() }
        };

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

        public GripperTransitionWindow(
            Func<MotorWorker?> getMotor,
            Func<SensorLink?> getLeft,
            Func<SensorLink?> getRight,
            Action<string>? log = null,
            GripperMotionMode initialMotionMode = GripperMotionMode.None)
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

            ScheduleSteps.CollectionChanged += (_, _) => RefreshStepIndices();
            ScheduleItemsControl.ItemsSource = ScheduleSteps;

            string initialPreset = initialMotionMode == GripperMotionMode.ZMinusReturn ? "z_minus" : "transition";
            ApplyPreset(initialPreset);
            SelectPreset(initialPreset);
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

        private void OnRefreshPortsClick(object sender, RoutedEventArgs e)
        {
            RefreshComPorts();
        }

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

        private void OnStartClick(object sender, RoutedEventArgs e)
        {
            var motor = ResolveMotor();
            if (motor == null)
            {
                MessageBox.Show(this, "STM32 motor/USB link is not connected.", "Not Connected",
                    MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            var snap = motor.Snapshot();
            if (!snap.ServoOnline)
            {
                MessageBox.Show(this, "The gripper servo is offline. Connect the STM32 link and wait for the servo handshake (or ping it on the main window).",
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
                    Path.GetDirectoryName(cfg.DbPath) ?? "recordings",
                    BuildDefaultDbFileName());
                _autoUpdatingDbPath = true;
                TxtDbPath.Text = fresh;
                _autoUpdatingDbPath = false;
                cfg = cfg with { DbPath = fresh };
            }

            // Pause idle haptic streamer while the runner owns valve synthesis/streaming
            SyncOwnHapticStreamer(false);

            _runner?.Stop();
            _runner?.Dispose();
            _activeRunVrefMv = cfg.VrefMv;
            _runner = new GripperTransitionRunner(motor, cfg, ResolveLeft, ResolveRight, _log);
            _runner.Start();

            BtnStart.IsEnabled = false;
            BtnStop.IsEnabled = true;
            SetScheduleEditable(false);
            TxtOnsets.Text = "Transitions: waiting for the closing phase...";
            TxtDbInfo.Text = cfg.DbPath;
        }

        private void OnStopClick(object sender, RoutedEventArgs e)
        {
            _runner?.Stop();
            BtnStop.IsEnabled = false;
            RefreshScheduleEditable();
        }

        private byte GetServoId()
        {
            return byte.TryParse(TxtServoId?.Text, out var id) && id > 0 ? id : MotorConstants.DefaultServoId;
        }

        private void OnServoIdTextChanged(object sender, TextChangedEventArgs e)
        {
            if (!_uiReady || _updatingServoUi) return;
            var motor = ResolveMotor();
            if (motor == null) return;
            if (byte.TryParse(TxtServoId?.Text, out var id) && id > 0)
            {
                motor.SetServoId(id);
            }
        }

        private void OnScanServoClick(object sender, RoutedEventArgs e)
        {
            ResolveMotor()?.ScanServo();
        }

        private void OnPingServoClick(object sender, RoutedEventArgs e)
        {
            ResolveMotor()?.PingServo(GetServoId());
        }

        // ------------------------------------------------------------------
        // Motion schedule editor
        // ------------------------------------------------------------------

        private void RefreshStepIndices()
        {
            for (int i = 0; i < ScheduleSteps.Count; i++)
                ScheduleSteps[i].IndexLabel = $"#{i + 1}";
        }

        private void SelectPreset(string tag)
        {
            foreach (ComboBoxItem item in CboPreset.Items)
            {
                if (string.Equals(item.Tag?.ToString(), tag, StringComparison.OrdinalIgnoreCase))
                {
                    CboPreset.SelectedItem = item;
                    break;
                }
            }
        }

        private void ReplaceSchedule(IEnumerable<GripperScheduleStep> steps)
        {
            ScheduleSteps.Clear();
            foreach (var step in steps) ScheduleSteps.Add(ScheduleStepVm.FromStep(step));
        }

        private void ApplyPreset(string tag)
        {
            GripperScheduleStep OpenSettle() => new() { Name = "Open & Settle", GripperAction = ScheduleGripperAction.Open, GripperSpeed = 150, GripperAccel = 20, DelayEndSec = 1.5 };
            GripperScheduleStep CloseHold(double holdSec) => new() { Name = "Close & Hold", GripperAction = ScheduleGripperAction.Close, GripperSpeed = 150, GripperAccel = 20, DelayEndSec = holdSec };
            GripperScheduleStep Release() => new() { Name = "Release", GripperAction = ScheduleGripperAction.Open, GripperSpeed = 150, GripperAccel = 20 };
            GripperScheduleStep Move(string name, ScheduleStepperDir dir, double velMmS, double endDelaySec) => new()
            {
                Name = name,
                StepperDir = dir,
                StepperDistanceMm = 10,
                StepperVelMmS = velMmS,
                StepperAccelMmS2 = 50,
                DelayEndSec = endDelaySec
            };

            var steps = tag switch
            {
                "z_minus" => new List<GripperScheduleStep>
                {
                    OpenSettle(), CloseHold(1.5),
                    Move("Z- Pull", ScheduleStepperDir.ZMinus, 2, 1.0),
                    Move("Return Z+", ScheduleStepperDir.ZPlus, 2, 0),
                    Release()
                },
                "x_plus" => new List<GripperScheduleStep>
                {
                    OpenSettle(), CloseHold(1.5),
                    Move("X+ Shear", ScheduleStepperDir.XPlus, 5, 1.0),
                    Move("Return X-", ScheduleStepperDir.XMinus, 5, 0),
                    Release()
                },
                "y_plus" => new List<GripperScheduleStep>
                {
                    OpenSettle(), CloseHold(1.5),
                    Move("Y+ Shear", ScheduleStepperDir.YPlus, 5, 1.0),
                    Move("Return Y-", ScheduleStepperDir.YMinus, 5, 0),
                    Release()
                },
                "force_grip" => new List<GripperScheduleStep>
                {
                    OpenSettle(),
                    new()
                    {
                        Name = "Grip to 2.0 N",
                        GripperAction = ScheduleGripperAction.GripToForce,
                        GripperTargetForceN = 2.0,
                        GripperSpeed = 150,
                        GripperAccel = 20,
                        DelayEndSec = 3.0
                    },
                    Release()
                },
                _ => new List<GripperScheduleStep> { OpenSettle(), CloseHold(3.0), Release() }
            };
            ReplaceSchedule(steps);
        }

        private void SetScheduleEditable(bool editable)
        {
            BtnAddStep.IsEnabled = editable;
            BtnSaveSchedule.IsEnabled = editable;
            BtnLoadSchedule.IsEnabled = editable;
            BtnClearSchedule.IsEnabled = editable;
            BtnLoadPreset.IsEnabled = editable;
        }

        private void RefreshScheduleEditable()
        {
            // "idle" covers the moment right after Start() before the run thread flips Running.
            bool locked = false;
            if (_runner != null)
            {
                var st = _runner.GetStatus();
                locked = st.Running || st.State == "idle";
            }
            SetScheduleEditable(!locked);
        }

        private void OnAddStepClick(object sender, RoutedEventArgs e)
        {
            var step = new GripperScheduleStep { Name = $"Step {ScheduleSteps.Count + 1}", DelayEndSec = 0.5 };
            ScheduleSteps.Add(ScheduleStepVm.FromStep(step));
        }

        private void OnMoveStepUpClick(object sender, RoutedEventArgs e)
        {
            if ((sender as FrameworkElement)?.Tag is not ScheduleStepVm vm) return;
            int i = ScheduleSteps.IndexOf(vm);
            if (i > 0) ScheduleSteps.Move(i, i - 1);
        }

        private void OnMoveStepDownClick(object sender, RoutedEventArgs e)
        {
            if ((sender as FrameworkElement)?.Tag is not ScheduleStepVm vm) return;
            int i = ScheduleSteps.IndexOf(vm);
            if (i >= 0 && i < ScheduleSteps.Count - 1) ScheduleSteps.Move(i, i + 1);
        }

        private void OnDeleteStepClick(object sender, RoutedEventArgs e)
        {
            if ((sender as FrameworkElement)?.Tag is ScheduleStepVm vm) ScheduleSteps.Remove(vm);
        }

        private void OnClearScheduleClick(object sender, RoutedEventArgs e)
        {
            ScheduleSteps.Clear();
        }

        private void OnLoadPresetClick(object sender, RoutedEventArgs e)
        {
            ApplyPreset((CboPreset.SelectedItem as ComboBoxItem)?.Tag?.ToString() ?? "transition");
        }

        private bool TryBuildSteps(out List<GripperScheduleStep> steps, out string error)
        {
            steps = new List<GripperScheduleStep>();
            error = "";
            if (ScheduleSteps.Count == 0)
            {
                error = "Add at least one schedule step.";
                return false;
            }
            for (int i = 0; i < ScheduleSteps.Count; i++)
            {
                if (!ScheduleSteps[i].ToStep(i + 1, out var step, out error)) return false;
                steps.Add(step);
            }
            return true;
        }

        private void OnSaveScheduleClick(object sender, RoutedEventArgs e)
        {
            if (!TryBuildSteps(out var steps, out string err))
            {
                MessageBox.Show(this, err, "Invalid Schedule", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            var dlg = new SaveFileDialog
            {
                Filter = "Schedule JSON (*.json)|*.json|All files (*.*)|*.*",
                FileName = "gripper_schedule.json"
            };
            if (dlg.ShowDialog(this) != true) return;

            try
            {
                File.WriteAllText(dlg.FileName, JsonSerializer.Serialize(steps, ScheduleJsonOptions));
            }
            catch (Exception ex)
            {
                MessageBox.Show(this, ex.Message, "Save Failed", MessageBoxButton.OK, MessageBoxImage.Error);
            }
        }

        private void OnLoadScheduleClick(object sender, RoutedEventArgs e)
        {
            var dlg = new OpenFileDialog
            {
                Filter = "Schedule JSON (*.json)|*.json|All files (*.*)|*.*"
            };
            if (dlg.ShowDialog(this) != true) return;

            try
            {
                var steps = JsonSerializer.Deserialize<List<GripperScheduleStep>>(File.ReadAllText(dlg.FileName), ScheduleJsonOptions);
                if (steps == null || steps.Count == 0 || steps.Any(s => s == null))
                {
                    MessageBox.Show(this, "The file does not contain any schedule steps.", "Load Failed",
                        MessageBoxButton.OK, MessageBoxImage.Warning);
                    return;
                }
                ReplaceSchedule(steps);
            }
            catch (Exception ex)
            {
                MessageBox.Show(this, ex.Message, "Load Failed", MessageBoxButton.OK, MessageBoxImage.Error);
            }
        }

        private string GetSelectedChamber()
        {
            return (CboChamber?.SelectedItem as ComboBoxItem)?.Tag?.ToString() ?? "Auto";
        }

        private int GetRepeatIndex()
        {
            return int.TryParse(TxtRepeat?.Text, out int n) && n > 0 ? n : 1;
        }

        private string BuildDefaultDbFileName()
        {
            string chamber = GetSelectedChamber();
            int rep = GetRepeatIndex();
            return $"exp1a_{chamber}_rep{rep}_{DateTime.Now:yyyyMMdd_HHmmss}.db";
        }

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

        private void OnChamberChanged(object sender, SelectionChangedEventArgs e)
        {
            RefreshAutoDbPath();
        }

        private void OnRepeatOrChamberChanged(object sender, TextChangedEventArgs e)
        {
            RefreshAutoDbPath();
        }

        private void OnDbPathTextChanged(object sender, TextChangedEventArgs e)
        {
            if (!_uiReady || _autoUpdatingDbPath) return;
            // Any user edit marks the path as custom so we stop auto-regenerating it.
            _dbPathCustomized = true;
        }

        private void OnPingEsp32Click(object sender, RoutedEventArgs e)
        {
            ResolveMotor()?.PingHaptic(0x5A);
        }

        private void OnStepEnableClick(object sender, RoutedEventArgs e)
        {
            var motor = ResolveMotor();
            if (motor == null) return;
            motor.Enable(!motor.Snapshot().Enabled);
        }

        private bool TryParseConfig(out GripperTransitionConfig cfg, out string error)
        {
            cfg = new GripperTransitionConfig();
            error = "";

            if (!int.TryParse(TxtOpenPos.Text, out int openPos))
            {
                error = "Open position must be an integer servo step.";
                return false;
            }
            if (!int.TryParse(TxtClosePos.Text, out int closePos))
            {
                error = "Close position must be an integer servo step.";
                return false;
            }
            openPos = Math.Clamp(openPos, MotorConstants.GripperPosMin, MotorConstants.GripperPosMax - 1);
            closePos = Math.Clamp(closePos, MotorConstants.GripperPosMin + 1, MotorConstants.GripperPosMax);
            if (closePos <= openPos)
            {
                error = "Close position must be greater than the open position.";
                return false;
            }

            if (!double.TryParse(TxtRateHz.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double rateHz) || rateHz < 5 || rateHz > 200)
            {
                error = "Sample rate must be 5..200 Hz.";
                return false;
            }
            if (!double.TryParse(TxtVref.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double vref) || vref <= 0)
            {
                error = "ADC Vref must be > 0 mV.";
                return false;
            }

            if (!TryBuildSteps(out var steps, out error)) return false;

            byte csIdx = Convert.ToByte(((ComboBoxItem)CboSpiCs.SelectedItem).Tag);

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
                Schedule = steps,
                SampleRateHz = rateHz,
                SpiCsIdx = csIdx,
                VrefMv = vref,
                DbPath = dbPath,
                ChamberTag = GetSelectedChamber(),
                RepeatIndex = GetRepeatIndex(),
                HapticMapping = PanelMapping.CurrentConfig
            };
            return true;
        }

        private void OnUiTick(object? sender, EventArgs e)
        {
            RefreshScheduleEditable();
            var external = _getMotor();
            bool externalConnected = external != null && external.Snapshot().Connected;

            BtnMotorConnect.IsEnabled = !externalConnected;
            if (!externalConnected)
            {
                BtnMotorConnect.Content = _ownMotor != null ? "Disconnect" : "Connect";
            }
            else
            {
                BtnMotorConnect.Content = "Connect";
            }

            var motor = ResolveMotor();
            if (motor != null && motor.Snapshot().Connected)
            {
                var ms = motor.Snapshot();
                string where = externalConnected ? "main window" : "this window";
                TxtComStatus.Text = $"STM32: connected ({motor.Port}, via {where})";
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

                BtnStepEnable.IsEnabled = _runner == null || !_runner.GetStatus().Running;
                BtnStepEnable.Content = ms.Enabled ? "Disable Stepper" : "Enable Stepper";
                TxtStepperPos.Text = $"X{ms.X:+0.0;-0.0;+0.0} Y{ms.Y:+0.0;-0.0;+0.0} Z{ms.Z:+0.0;-0.0;+0.0} ({(ms.Enabled ? "ON" : "OFF")})";
                TxtStepperPos.Foreground = ms.Enabled ? Brushes.ForestGreen : Brushes.DimGray;
                if (_runner == null || !_runner.GetStatus().Running)
                {
                    TxtLiveStep.Text = $"{ms.X:+0.0;-0.0;0.0} {ms.Y:+0.0;-0.0;0.0} {ms.Z:+0.0;-0.0;0.0}";
                }
            }
            else if (_ownMotor != null)
            {
                var ms = _ownMotor.Snapshot();
                TxtComStatus.Text = string.IsNullOrEmpty(ms.Error)
                    ? $"STM32: connecting to {_ownMotor.Port}..."
                    : $"STM32: error — {ms.Error}";
                TxtComStatus.Foreground = string.IsNullOrEmpty(ms.Error) ? Brushes.DarkOrange : Brushes.Crimson;
                BtnScanServo.IsEnabled = false;
                BtnPingServo.IsEnabled = false;
                BtnStepEnable.IsEnabled = false;
                TxtServoStatus.Text = "Offline";
                TxtServoStatus.Foreground = Brushes.Gray;
                TxtStepperPos.Text = "Stepper: ---";
            }
            else
            {
                TxtComStatus.Text = "STM32: not connected — pick a port above and click Connect";
                TxtComStatus.Foreground = Brushes.Gray;
                BtnScanServo.IsEnabled = false;
                BtnPingServo.IsEnabled = false;
                BtnStepEnable.IsEnabled = false;
                TxtServoStatus.Text = "Offline";
                TxtServoStatus.Foreground = Brushes.Gray;
                TxtStepperPos.Text = "Stepper: ---";
            }

            var motorSnap = motor?.Snapshot();
            bool motorConnected = motorSnap != null && motorSnap.Connected;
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

            bool runnerActive = _runner != null && _runner.GetStatus().Running;
            bool wantIdleStreamer = !externalConnected && motor != null && motor.Snapshot().Connected && !runnerActive;
            SyncOwnHapticStreamer(wantIdleStreamer);
            _ownHapticStreamer?.UpdateSensors(ResolveLeft(), ResolveRight());

            UpdateRightColumn(motorSnap, motorConnected);

            if (_runner == null)
            {
                return;
            }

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
            {
                TxtOnsets.Text = "Transitions: " + onsets.Describe();
            }
            else if (st.LeftOnsetSec.HasValue || st.RightOnsetSec.HasValue || st.ValveOnsetSec.HasValue)
            {
                TxtOnsets.Text = $"Transitions: L {st.LeftOnsetSec:F2} s | R {st.RightOnsetSec:F2} s | valve {st.ValveOnsetSec:F2} s";
            }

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
                double vmax = s.AdcMv.Where(v => !double.IsNaN(v)).DefaultIfEmpty(0).Max();
                TxtLiveValve.Text = $"{vmax:F0}";
                if (!double.IsNaN(s.StepX) && !double.IsNaN(s.StepZ))
                    TxtLiveStep.Text = $"{s.StepX:+0.0;-0.0;0.0} {s.StepY:+0.0;-0.0;0.0} {s.StepZ:+0.0;-0.0;0.0}";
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

        private void OnHapticMapSizeChanged(object sender, SizeChangedEventArgs e)
        {
            DrawHapticValveMap(_lastHapticPayload, PanelMapping.CurrentConfig);
        }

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
                var head = new Polygon
                {
                    Fill = shearBrush,
                    Points = new PointCollection
                    {
                        new Point(hx, hy),
                        new Point(hx - ux * 9 - uy * 4.5, hy - uy * 9 + ux * 4.5),
                        new Point(hx - ux * 9 + uy * 4.5, hy - uy * 9 - ux * 4.5)
                    }
                };
                CanvasHapticMap.Children.Add(head);
            }
        }
    }

    /// <summary>
    /// Editable view-model for one schedule card. Numeric inputs stay as text so partial
    /// typing never fails a binding; they are parsed and range-checked in <see cref="ToStep"/>.
    /// </summary>
    public sealed class ScheduleStepVm : INotifyPropertyChanged
    {
        public static Array GripperActions { get; } = Enum.GetValues(typeof(ScheduleGripperAction));
        public static Array StepperDirs { get; } = Enum.GetValues(typeof(ScheduleStepperDir));

        public event PropertyChangedEventHandler? PropertyChanged;

        private string _name = "Step";
        private string _indexLabel = "";
        private string _delayStartText = "0";
        private ScheduleGripperAction _gripperAction = ScheduleGripperAction.Keep;
        private string _gripperTargetPosText = "";
        private string _gripperSpeedText = "";
        private string _gripperAccelText = "";
        private string _gripperTargetForceText = "2.0";
        private ScheduleStepperDir _stepperDir = ScheduleStepperDir.None;
        private string _stepperDistanceText = "";
        private string _stepperVelText = "";
        private string _stepperAccelText = "";
        private string _delayEndText = "0";

        public string Name { get => _name; set => Set(ref _name, value); }
        public string IndexLabel { get => _indexLabel; set => Set(ref _indexLabel, value); }
        public string DelayStartText { get => _delayStartText; set => Set(ref _delayStartText, value); }
        public string GripperTargetPosText { get => _gripperTargetPosText; set => Set(ref _gripperTargetPosText, value); }
        public string GripperSpeedText { get => _gripperSpeedText; set => Set(ref _gripperSpeedText, value); }
        public string GripperAccelText { get => _gripperAccelText; set => Set(ref _gripperAccelText, value); }
        public string GripperTargetForceText { get => _gripperTargetForceText; set => Set(ref _gripperTargetForceText, value); }
        public string StepperDistanceText { get => _stepperDistanceText; set => Set(ref _stepperDistanceText, value); }
        public string StepperVelText { get => _stepperVelText; set => Set(ref _stepperVelText, value); }
        public string StepperAccelText { get => _stepperAccelText; set => Set(ref _stepperAccelText, value); }
        public string DelayEndText { get => _delayEndText; set => Set(ref _delayEndText, value); }

        public ScheduleGripperAction GripperAction
        {
            get => _gripperAction;
            set
            {
                if (!Set(ref _gripperAction, value)) return;
                Notify(nameof(IsCustomGripperPos));
                Notify(nameof(IsGripperActive));
                Notify(nameof(IsGripToForce));
                Notify(nameof(CustomPosVisibility));
                Notify(nameof(ForceTargetVisibility));
            }
        }

        public ScheduleStepperDir StepperDir
        {
            get => _stepperDir;
            set
            {
                if (!Set(ref _stepperDir, value)) return;
                Notify(nameof(HasStepperMove));
            }
        }

        public bool IsCustomGripperPos => GripperAction == ScheduleGripperAction.CustomPos;
        public bool IsGripperActive => GripperAction != ScheduleGripperAction.Keep;
        public bool IsGripToForce => GripperAction == ScheduleGripperAction.GripToForce;
        public Visibility CustomPosVisibility => IsGripToForce ? Visibility.Collapsed : Visibility.Visible;
        public Visibility ForceTargetVisibility => IsGripToForce ? Visibility.Visible : Visibility.Collapsed;
        public bool HasStepperMove => StepperDir != ScheduleStepperDir.None;

        private bool Set<T>(ref T field, T value, [CallerMemberName] string? prop = null)
        {
            if (EqualityComparer<T>.Default.Equals(field, value)) return false;
            field = value;
            Notify(prop);
            return true;
        }

        private void Notify(string? prop) => PropertyChanged?.Invoke(this, new PropertyChangedEventArgs(prop));

        private static string Fmt(double v) => v.ToString("G", CultureInfo.InvariantCulture);

        private static bool TryNum(string? text, out double v) =>
            double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out v) && double.IsFinite(v);

        private static bool TryInt(string? text, out int v) =>
            int.TryParse(text, NumberStyles.Integer, CultureInfo.InvariantCulture, out v);

        public static ScheduleStepVm FromStep(GripperScheduleStep step) => new()
        {
            Name = step.Name,
            DelayStartText = Fmt(step.DelayStartSec),
            GripperAction = step.GripperAction,
            GripperTargetPosText = step.GripperTargetPos.ToString(CultureInfo.InvariantCulture),
            GripperSpeedText = step.GripperSpeed.ToString(CultureInfo.InvariantCulture),
            GripperAccelText = step.GripperAccel.ToString(CultureInfo.InvariantCulture),
            GripperTargetForceText = Fmt(step.GripperTargetForceN),
            StepperDir = step.StepperDir,
            StepperDistanceText = Fmt(step.StepperDistanceMm),
            StepperVelText = Fmt(step.StepperVelMmS),
            StepperAccelText = Fmt(step.StepperAccelMmS2),
            DelayEndText = Fmt(step.DelayEndSec)
        };

        /// <summary>
        /// Parses and range-checks this card. Gripper fields are only checked when the gripper acts
        /// (Pos only for CustomPos); stepper fields only when a direction is selected.
        /// Unused fields keep the <see cref="GripperScheduleStep"/> defaults.
        /// </summary>
        public bool ToStep(int stepNumber, out GripperScheduleStep step, out string error)
        {
            step = new GripperScheduleStep();
            error = "";
            string prefix = $"Step {stepNumber}: ";

            if (!TryNum(DelayStartText, out double delayStart) || delayStart < 0)
            {
                error = prefix + "start delay must be a number >= 0 s.";
                return false;
            }
            if (!TryNum(DelayEndText, out double delayEnd) || delayEnd < 0)
            {
                error = prefix + "end delay must be a number >= 0 s.";
                return false;
            }

            int pos = step.GripperTargetPos, speed = step.GripperSpeed, accel = step.GripperAccel;
            double force = step.GripperTargetForceN;
            if (GripperAction != ScheduleGripperAction.Keep)
            {
                if (!TryInt(GripperSpeedText, out speed) || speed < MotorConstants.GripperSpeedMin || speed > MotorConstants.GripperSpeedMax)
                {
                    error = prefix + $"gripper speed must be an integer {MotorConstants.GripperSpeedMin}..{MotorConstants.GripperSpeedMax}.";
                    return false;
                }
                if (!TryInt(GripperAccelText, out accel) || accel < MotorConstants.GripperAccelMin || accel > MotorConstants.GripperAccelMax)
                {
                    error = prefix + $"gripper acceleration must be an integer {MotorConstants.GripperAccelMin}..{MotorConstants.GripperAccelMax}.";
                    return false;
                }
                if (GripperAction == ScheduleGripperAction.CustomPos &&
                    (!TryInt(GripperTargetPosText, out pos) || pos < MotorConstants.GripperPosMin || pos > MotorConstants.GripperPosMax))
                {
                    error = prefix + $"gripper position must be an integer {MotorConstants.GripperPosMin}..{MotorConstants.GripperPosMax}.";
                    return false;
                }
                if (GripperAction == ScheduleGripperAction.GripToForce &&
                    (!TryNum(GripperTargetForceText, out force) || force < 0.05 || force > 25.0))
                {
                    error = prefix + "grip target force must be 0.05..25 N.";
                    return false;
                }
            }

            double dist = step.StepperDistanceMm, vel = step.StepperVelMmS, stepAccel = step.StepperAccelMmS2;
            if (StepperDir != ScheduleStepperDir.None)
            {
                bool isZ = StepperDir is ScheduleStepperDir.ZPlus or ScheduleStepperDir.ZMinus;
                double maxVel = isZ ? 50 : 100;
                if (!TryNum(StepperDistanceText, out dist) || dist <= 0 || dist > 200)
                {
                    error = prefix + "stepper distance must be > 0 and <= 200 mm.";
                    return false;
                }
                if (!TryNum(StepperVelText, out vel) || vel < 1 || vel > maxVel)
                {
                    error = prefix + $"stepper velocity must be 1..{maxVel:F0} mm/s.";
                    return false;
                }
                if (!TryNum(StepperAccelText, out stepAccel) || stepAccel < 10 || stepAccel > 1000)
                {
                    error = prefix + "stepper acceleration must be 10..1000 mm/s^2.";
                    return false;
                }
            }

            step = new GripperScheduleStep
            {
                Name = string.IsNullOrWhiteSpace(Name) ? $"Step {stepNumber}" : Name.Trim(),
                DelayStartSec = delayStart,
                GripperAction = GripperAction,
                GripperTargetPos = pos,
                GripperSpeed = speed,
                GripperAccel = accel,
                GripperTargetForceN = force,
                StepperDir = StepperDir,
                StepperDistanceMm = dist,
                StepperVelMmS = vel,
                StepperAccelMmS2 = stepAccel,
                DelayEndSec = delayEnd
            };
            return true;
        }
    }
}
