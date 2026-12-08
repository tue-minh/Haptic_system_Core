using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Diagnostics;
using System.Globalization;
using System.IO.Ports;
using System.Linq;
using System.Runtime.InteropServices;
using System.Threading;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Shapes;
using System.Windows.Threading;
using ControlGui.Core.Haptic;
using ControlGui.Core.Motor;

namespace ControlGui.Wpf.Windows
{
    public partial class ValveManualWindow : Window
    {
        [DllImport("winmm.dll", EntryPoint = "timeBeginPeriod")]
        private static extern uint TimeBeginPeriod(uint uMilliseconds);

        [DllImport("winmm.dll", EntryPoint = "timeEndPeriod")]
        private static extern uint TimeEndPeriod(uint uMilliseconds);

        private sealed class ValveRowUi
        {
            public required int Index;
            public required Slider Slider;
            public required TextBox TxtValue;
            public required TextBlock TxtUnit;
            public required TextBlock TxtMeta;
            public bool Updating;
        }

        public sealed record JndTrial(
            int No,
            string Valves,
            string Direction,
            double Start,
            double Stop,
            double Delta,
            string Unit,
            string Time);

        private readonly record struct AdcPlotSample(double TimeSec, double[] Mv);

        private static readonly (string Name, string Desc)[] ValveDefs =
        {
            ("A", "Valve A (Ch 0 · Tip +Y)"),
            ("B", "Valve B (Ch 1 · Mid Fz)"),
            ("C", "Valve C (Ch 2 · Base -Y)"),
            ("D", "Valve D (Ch 3 · Left +X)"),
            ("E", "Valve E (Ch 4 · Right -X)")
        };

        private static readonly Brush[] AdcBrushes =
        {
            new SolidColorBrush(Color.FromRgb(0xD3, 0x2F, 0x2F)), // CH0
            new SolidColorBrush(Color.FromRgb(0xE6, 0x51, 0x00)), // CH1
            new SolidColorBrush(Color.FromRgb(0x2E, 0x7D, 0x32)), // CH2
            new SolidColorBrush(Color.FromRgb(0x15, 0x65, 0xC0)), // CH3
            new SolidColorBrush(Color.FromRgb(0x6A, 0x1B, 0x9A)), // CH4
        };

        private readonly ValveRowUi[] _valveRows = new ValveRowUi[5];
        private readonly double[] _targetBytes = new double[5];   // canonical 0..255 wire value
        private readonly object _targetLock = new();
        private readonly object _statsLock = new();
        private readonly TueBinaryEncoder _encoder = new();

        private bool _uiReady = false;
        private bool _unitIsVolt = false;

        // ---- JND ramp state ----
        private readonly ObservableCollection<JndTrial> _jndTrials = new();
        private readonly DispatcherTimer _jndTimer;
        private bool _jndRunning = false;
        private bool _jndVolt = true;
        private bool _jndRampUp = true;
        private double _jndStartValue = 0.0;
        private double _jndEndValue = 0.0;
        private double _jndStep = 0.0;
        private double _jndCurrent = 0.0;
        private int _jndTrialNo = 0;
        private int[] _jndValveIdx = Array.Empty<int>();
        private DateTime _jndStartedAt;

        private readonly List<AdcPlotSample> _adcHistory = new(450);
        private readonly Stopwatch _plotSw = Stopwatch.StartNew();
        private readonly DispatcherTimer _uiTimer;

        private MotorWorker? _motor;
        private Thread? _txThread;
        private CancellationTokenSource? _txCts;

        private long _txSent = 0;
        private long _txErrors = 0;
        private double _txRateHz = 0.0;
        private byte[] _lastWireFrame = Array.Empty<byte>();
        private uint _lastAdcSeqSeen = uint.MaxValue;

        public ValveManualWindow()
        {
            InitializeComponent();
            BuildValveControls();
            RefreshComPorts();

            PanelAdc.ApplyRequested += (enable, busId, csIdx, periodMs) =>
            {
                _motor?.ConfigureSpiAdc(enable, busId, csIdx, periodMs);
            };
            PanelAdc.ReadRequested += () =>
            {
                _motor?.ReadSpiAdc();
            };

            PanelMapping.ApplyRequested += (vMin, vMax, fThresh, fRated, saveEeprom) =>
            {
                _motor?.SetHapticMapping(vMin, vMax, fThresh, fRated, saveEeprom);
            };
            PanelMapping.ReadRequested += () =>
            {
                _motor?.ReadHapticMapping();
            };
            PanelMapping.MappingChanged += _ => OnMappingChanged();

            _jndTimer = new DispatcherTimer();
            _jndTimer.Tick += OnJndTick;
            GridJndTrials.ItemsSource = _jndTrials;
            ApplyJndDefaults();
            _uiReady = true;

            _uiTimer = new DispatcherTimer { Interval = TimeSpan.FromMilliseconds(33) };
            _uiTimer.Tick += OnUiTick;
            _uiTimer.Start();

            Closing += (_, _) =>
            {
                _uiTimer.Stop();
                _jndTimer.Stop();
                StopStreamerAndVent();
                DisconnectMotor();
            };
        }

        private void OnMappingChanged()
        {
            RefreshValveMetas();
            if (_unitIsVolt)
            {
                ApplyUnitToRows();
            }
            UpdateJndRateLabel();
        }

        private void BuildValveControls()
        {
            for (int i = 0; i < 5; i++)
            {
                int idx = i;
                var border = new Border
                {
                    Background = Brushes.White,
                    BorderBrush = new SolidColorBrush(Color.FromRgb(0xE0, 0xE0, 0xE0)),
                    BorderThickness = new Thickness(1),
                    CornerRadius = new CornerRadius(4),
                    Padding = new Thickness(8, 6, 8, 6),
                    Margin = new Thickness(0, 0, 0, 6)
                };

                var stack = new StackPanel();

                var headerGrid = new Grid();
                headerGrid.ColumnDefinitions.Add(new ColumnDefinition { Width = new GridLength(1, GridUnitType.Star) });
                headerGrid.ColumnDefinitions.Add(new ColumnDefinition { Width = GridLength.Auto });

                var lblName = new TextBlock
                {
                    Text = ValveDefs[idx].Desc,
                    FontWeight = FontWeights.SemiBold,
                    Foreground = AdcBrushes[idx],
                    VerticalAlignment = VerticalAlignment.Center
                };
                var lblMeta = new TextBlock
                {
                    Text = "Byte:   0 | F:  0.0 N | DAC: 0.00 V",
                    FontFamily = new FontFamily("Consolas"),
                    FontSize = 11,
                    Foreground = new SolidColorBrush(Color.FromRgb(0x42, 0x42, 0x42)),
                    VerticalAlignment = VerticalAlignment.Center
                };
                Grid.SetColumn(lblName, 0);
                Grid.SetColumn(lblMeta, 1);
                headerGrid.Children.Add(lblName);
                headerGrid.Children.Add(lblMeta);
                stack.Children.Add(headerGrid);

                var ctrlGrid = new Grid { Margin = new Thickness(0, 4, 0, 0) };
                ctrlGrid.ColumnDefinitions.Add(new ColumnDefinition { Width = new GridLength(1, GridUnitType.Star) });
                ctrlGrid.ColumnDefinitions.Add(new ColumnDefinition { Width = new GridLength(54) });
                ctrlGrid.ColumnDefinitions.Add(new ColumnDefinition { Width = GridLength.Auto });
                ctrlGrid.ColumnDefinitions.Add(new ColumnDefinition { Width = new GridLength(42) });

                var slider = new Slider
                {
                    Minimum = 0,
                    Maximum = 100,
                    Value = 0,
                    TickFrequency = 1,
                    IsSnapToTickEnabled = false,
                    VerticalAlignment = VerticalAlignment.Center,
                    Margin = new Thickness(0, 0, 8, 0)
                };
                var txtValue = new TextBox
                {
                    Text = "0.0",
                    VerticalContentAlignment = VerticalAlignment.Center,
                    HorizontalContentAlignment = HorizontalAlignment.Right,
                    FontFamily = new FontFamily("Consolas"),
                    Margin = new Thickness(0, 0, 4, 0)
                };
                var lblUnit = new TextBlock
                {
                    Text = "%",
                    VerticalAlignment = VerticalAlignment.Center,
                    Foreground = Brushes.Gray,
                    Margin = new Thickness(0, 0, 8, 0)
                };
                var btnZero = new Button
                {
                    Content = "0",
                    Padding = new Thickness(6, 2, 6, 2),
                    ToolTip = $"Zero Valve {ValveDefs[idx].Name}"
                };

                Grid.SetColumn(slider, 0);
                Grid.SetColumn(txtValue, 1);
                Grid.SetColumn(lblUnit, 2);
                Grid.SetColumn(btnZero, 3);
                ctrlGrid.Children.Add(slider);
                ctrlGrid.Children.Add(txtValue);
                ctrlGrid.Children.Add(lblUnit);
                ctrlGrid.Children.Add(btnZero);
                stack.Children.Add(ctrlGrid);

                border.Child = stack;
                PanelValveSliders.Children.Add(border);

                var row = new ValveRowUi
                {
                    Index = idx,
                    Slider = slider,
                    TxtValue = txtValue,
                    TxtUnit = lblUnit,
                    TxtMeta = lblMeta
                };
                _valveRows[idx] = row;

                slider.ValueChanged += (_, _) =>
                {
                    if (row.Updating) return;
                    SetValveValue(idx, slider.Value, fromSlider: true);
                };

                txtValue.TextChanged += (_, _) =>
                {
                    if (row.Updating) return;
                    if (double.TryParse(txtValue.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double v))
                    {
                        SetValveValue(idx, Math.Clamp(v, 0.0, slider.Maximum), fromSlider: false);
                    }
                };

                btnZero.Click += (_, _) => SetValveValue(idx, 0.0, fromSlider: false, forceSyncBoth: true);
            }
        }

        // ------------------------------------------------------------------
        // Unit-aware valve targets (canonical value = wire byte 0..255)
        // ------------------------------------------------------------------

        private static string ComboTag(ComboBox combo, string fallback) =>
            (combo.SelectedItem as ComboBoxItem)?.Tag?.ToString() ?? fallback;

        private double MaxUnitValue(bool volt)
        {
            double vmax = PanelMapping.CurrentConfig.VMaxV;
            return volt ? Math.Max(0.01, vmax) : 100.0;
        }

        private static string FormatUnitValue(double value, bool volt) =>
            volt ? value.ToString("F2", CultureInfo.InvariantCulture)
                 : value.ToString("F1", CultureInfo.InvariantCulture);

        private double ByteFromValue(double value, bool volt)
        {
            if (!volt)
                return Math.Clamp(value, 0.0, 100.0) * 255.0 / 100.0;
            return VoltageToByte(value);
        }

        private double ValueFromByte(double byteValue, bool volt)
        {
            byteValue = Math.Clamp(byteValue, 0.0, 255.0);
            if (!volt)
                return byteValue * 100.0 / 255.0;
            return ByteToVoltage(byteValue);
        }

        /// <summary>First wire byte that actually opens the valve (force above deadband).</summary>
        private double MinOpenByte()
        {
            var cfg = PanelMapping.CurrentConfig;
            double lsb = HapticConstants.ForceLsbN;
            return Math.Clamp(Math.Floor(cfg.FThreshN / lsb) + 1.0, 1.0, 255.0);
        }

        /// <summary>Map a desired valve voltage (V) to the CAN 0x300 wire byte.</summary>
        private double VoltageToByte(double voltage)
        {
            var cfg = PanelMapping.CurrentConfig;
            if (voltage <= 0.0) return 0.0;

            double force;
            if (voltage <= cfg.VMinV)
            {
                // The valve jumps from 0 to V_min as soon as it opens.
                return MinOpenByte();
            }
            else if (voltage >= cfg.VMaxV)
            {
                force = cfg.FRatedN;
            }
            else
            {
                double slope = (cfg.FRatedN - cfg.FThreshN) /
                               Math.Max(0.01, cfg.VMaxV - cfg.VMinV);
                force = cfg.FThreshN + (voltage - cfg.VMinV) * slope;
            }
            return Math.Clamp(Math.Round(force / HapticConstants.ForceLsbN), MinOpenByte(), 255.0);
        }

        /// <summary>Map a wire byte back to the voltage the mapping produces.</summary>
        private double ByteToVoltage(double byteValue)
        {
            byteValue = Math.Clamp(byteValue, 0.0, 255.0);
            if (byteValue < 0.5) return 0.0;
            double forceN = byteValue * HapticConstants.ForceLsbN;
            return PanelMapping.CurrentConfig.ComputeVoltage(forceN);
        }

        private void SetValveValue(int idx, double value, bool fromSlider, bool forceSyncBoth = false)
        {
            double max = MaxUnitValue(_unitIsVolt);
            value = Math.Clamp(value, 0.0, max);
            double byteValue = ByteFromValue(value, _unitIsVolt);

            lock (_targetLock)
            {
                _targetBytes[idx] = byteValue;
            }

            var row = _valveRows[idx];
            row.Updating = true;
            if (!fromSlider || forceSyncBoth)
            {
                row.Slider.Value = value;
            }
            if (fromSlider || forceSyncBoth)
            {
                row.TxtValue.Text = FormatUnitValue(value, _unitIsVolt);
            }
            row.Updating = false;

            UpdateRowMeta(row, byteValue);
        }

        private void SetValveByte(int idx, double byteValue)
        {
            byteValue = Math.Clamp(byteValue, 0.0, 255.0);
            lock (_targetLock)
            {
                _targetBytes[idx] = byteValue;
            }

            var row = _valveRows[idx];
            double value = ValueFromByte(byteValue, _unitIsVolt);
            row.Updating = true;
            row.Slider.Value = Math.Clamp(value, row.Slider.Minimum, row.Slider.Maximum);
            row.TxtValue.Text = FormatUnitValue(value, _unitIsVolt);
            row.Updating = false;
            UpdateRowMeta(row, byteValue);
        }

        private void ApplyUnitToRows()
        {
            bool volt = _unitIsVolt;
            double max = MaxUnitValue(volt);

            for (int i = 0; i < 5; i++)
            {
                var row = _valveRows[i];
                if (row == null) continue;

                double byteValue;
                lock (_targetLock) { byteValue = _targetBytes[i]; }
                double value = Math.Clamp(ValueFromByte(byteValue, volt), 0.0, max);

                row.Updating = true;
                row.Slider.Maximum = max;
                row.Slider.TickFrequency = volt ? 0.01 : 1.0;
                row.Slider.Value = value;
                row.TxtValue.Text = FormatUnitValue(value, volt);
                row.TxtUnit.Text = volt ? "V" : "%";
                row.Updating = false;

                UpdateRowMeta(row, byteValue);
            }

            TxtUnitInfo.Text = volt
                ? $"0 – {max:F2} V  (voltage mapping)"
                : "0 – 100 %  (force 0–25.5 N)";
        }

        private void OnSliderUnitChanged(object sender, SelectionChangedEventArgs e)
        {
            if (!_uiReady) return;
            _unitIsVolt = ComboTag(CboSliderUnit, "pct") == "volt";
            ApplyUnitToRows();
        }

        private void RefreshValveMetas()
        {
            for (int i = 0; i < 5; i++)
            {
                var row = _valveRows[i];
                if (row == null) continue;
                double byteValue;
                lock (_targetLock) { byteValue = _targetBytes[i]; }
                UpdateRowMeta(row, byteValue);
            }
        }

        private void UpdateRowMeta(ValveRowUi row, double byteValue)
        {
            int uByte = (int)Math.Clamp(Math.Round(byteValue), 0, 255);
            double forceN = uByte * HapticConstants.ForceLsbN;
            double vDac = PanelMapping.CurrentConfig.ComputeVoltage(forceN);
            row.TxtMeta.Text = $"Byte: {uByte,3} | F: {forceN,4:F1} N | DAC: {vDac:F2} V";
        }

        // ------------------------------------------------------------------
        // Connection & 100 Hz Streamer
        // ------------------------------------------------------------------

        private void RefreshComPorts()
        {
            string? prev = CboComPort.SelectedItem as string;
            CboComPort.Items.Clear();
            var ports = SerialPort.GetPortNames().OrderBy(p => p, StringComparer.OrdinalIgnoreCase).ToList();
            foreach (var p in ports) CboComPort.Items.Add(p);
            CboComPort.Items.Add("MOCK_PORT");

            if (!string.IsNullOrEmpty(prev) && CboComPort.Items.Contains(prev))
                CboComPort.SelectedItem = prev;
            else if (ports.Count > 0)
                CboComPort.SelectedIndex = 0;
            else
                CboComPort.SelectedIndex = CboComPort.Items.Count - 1;
        }

        private void OnRefreshPortsClick(object sender, RoutedEventArgs e)
        {
            RefreshComPorts();
        }

        private void OnConnectClick(object sender, RoutedEventArgs e)
        {
            if (_motor != null)
            {
                StopStreamerAndVent();
                DisconnectMotor();
                BtnConnect.Content = "Connect";
                CboComPort.IsEnabled = true;
                BtnPingEsp32.IsEnabled = false;
                TxtComStatus.Text = "Disconnected";
                TxtComStatus.Foreground = Brushes.Gray;
                PanelAdc.Clear();
                return;
            }

            string? port = CboComPort.SelectedItem as string;
            if (string.IsNullOrWhiteSpace(port))
            {
                MessageBox.Show(this, "Select a COM port first.", "COM Port", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            _motor = new MotorWorker(port, 1_000_000, pollHz: 25.0);
            _motor.Start();
            BtnConnect.Content = "Disconnect";
            CboComPort.IsEnabled = false;
            TxtComStatus.Text = $"Connecting to {port}...";
            TxtComStatus.Foreground = Brushes.DarkOrange;
        }

        private void DisconnectMotor()
        {
            if (_motor != null)
            {
                _motor.Shutdown();
                _motor.Dispose();
                _motor = null;
            }
        }

        private void SyncStreamer(bool motorConnected)
        {
            bool want = motorConnected && _motor != null && ChkStream.IsChecked == true;
            if (want && _txThread == null)
            {
                _txCts = new CancellationTokenSource();
                _txThread = new Thread(() => RunStreamLoop(_txCts.Token))
                {
                    IsBackground = true,
                    Name = "ValveManualStreamer"
                };
                _txThread.Start();
            }
            else if (!want && _txThread != null)
            {
                StopStreamerAndVent();
            }
        }

        private void StopStreamerAndVent()
        {
            if (_txCts != null)
            {
                _txCts.Cancel();
                _txThread?.Join(500);
                _txCts.Dispose();
                _txCts = null;
                _txThread = null;
            }
            if (_motor != null && _motor.Snapshot().Connected)
            {
                byte[] zeroFrame = _encoder.Encode(new byte[8]);
                _motor.WriteFrame(zeroFrame);
                lock (_statsLock)
                {
                    _lastWireFrame = zeroFrame;
                    _txRateHz = 0.0;
                }
            }
        }

        private void RunStreamLoop(CancellationToken token)
        {
            bool timerRaised = false;
            if (RuntimeInformation.IsOSPlatform(OSPlatform.Windows))
            {
                try { timerRaised = TimeBeginPeriod(1) == 0; } catch { }
            }

            try
            {
                var loopSw = Stopwatch.StartNew();
                var rateSw = Stopwatch.StartNew();
                long periodTicks = (long)(Stopwatch.Frequency * HapticConstants.PeriodSec);
                long nextTick = loopSw.ElapsedTicks;
                int rateCount = 0;
                byte counter = 0;

                while (!token.IsCancellationRequested)
                {
                    long cur = loopSw.ElapsedTicks;
                    if (cur < nextTick)
                    {
                        long remMs = (nextTick - cur) * 1000 / Stopwatch.Frequency;
                        if (remMs > 1) Thread.Sleep((int)(remMs - 1));
                        while (loopSw.ElapsedTicks < nextTick && !token.IsCancellationRequested)
                            Thread.SpinWait(10);
                    }
                    nextTick += periodTicks;

                    var motor = _motor;
                    if (motor == null) continue;

                    byte[] payload = new byte[8];
                    lock (_targetLock)
                    {
                        for (int i = 0; i < 5; i++)
                            payload[i] = (byte)Math.Clamp((int)Math.Round(_targetBytes[i]), 0, 255);
                    }
                    payload[5] = 0;
                    payload[6] = 0;
                    payload[7] = counter++;

                    byte[] wireFrame = _encoder.Encode(payload);
                    bool ok = false;
                    try
                    {
                        ok = motor.WriteFrame(wireFrame) == wireFrame.Length;
                    }
                    catch
                    {
                        ok = false;
                    }

                    rateCount++;
                    double? newHz = null;
                    if (rateSw.ElapsedMilliseconds >= 500)
                    {
                        newHz = rateCount / (rateSw.ElapsedMilliseconds / 1000.0);
                        rateCount = 0;
                        rateSw.Restart();
                    }

                    lock (_statsLock)
                    {
                        if (ok) _txSent++; else _txErrors++;
                        if (newHz.HasValue) _txRateHz = newHz.Value;
                        _lastWireFrame = wireFrame;
                    }
                }
            }
            finally
            {
                if (timerRaised)
                {
                    try { TimeEndPeriod(1); } catch { }
                }
            }
        }

        // ------------------------------------------------------------------
        // UI Actions
        // ------------------------------------------------------------------

        private void OnStreamToggled(object sender, RoutedEventArgs e)
        {
            bool connected = _motor?.Snapshot().Connected == true;
            SyncStreamer(connected);
        }

        private void OnVentAllClick(object sender, RoutedEventArgs e)
        {
            for (int i = 0; i < 5; i++)
                SetValveValue(i, 0.0, fromSlider: false, forceSyncBoth: true);
        }

        private void OnSetAllPresetClick(object sender, RoutedEventArgs e)
        {
            if (sender is Button btn &&
                double.TryParse(btn.Tag?.ToString(), NumberStyles.Float, CultureInfo.InvariantCulture, out double pct))
            {
                double value = pct / 100.0 * MaxUnitValue(_unitIsVolt);
                for (int i = 0; i < 5; i++)
                    SetValveValue(i, value, fromSlider: false, forceSyncBoth: true);
            }
        }

        private void OnPingEsp32Click(object sender, RoutedEventArgs e)
        {
            _motor?.PingHaptic(0x5A);
        }

        // ------------------------------------------------------------------
        // JND ramp test
        // ------------------------------------------------------------------

        private static string FormatJnd(double value, bool volt) => FormatUnitValue(value, volt);

        private void ApplyJndDefaults()
        {
            bool volt = ComboTag(CboJndUnit, "volt") == "volt";
            var cfg = PanelMapping.CurrentConfig;

            if (volt)
            {
                TxtJndStart.Text = cfg.VMinV.ToString("F2", CultureInfo.InvariantCulture);
                TxtJndEnd.Text = cfg.VMaxV.ToString("F2", CultureInfo.InvariantCulture);
                TxtJndStep.Text = "0.02";
            }
            else
            {
                TxtJndStart.Text = "0.0";
                TxtJndEnd.Text = "100.0";
                TxtJndStep.Text = "2.0";
            }
            TxtJndInterval.Text = "200";
            UpdateJndRateLabel();
        }

        private void OnJndDefaultsClick(object sender, RoutedEventArgs e)
        {
            ApplyJndDefaults();
        }

        private void OnJndUnitChanged(object sender, SelectionChangedEventArgs e)
        {
            if (!_uiReady) return;
            _jndVolt = ComboTag(CboJndUnit, "volt") == "volt";
            ApplyJndDefaults();
        }

        private void OnJndParamTextChanged(object sender, TextChangedEventArgs e)
        {
            if (!_uiReady) return;
            UpdateJndRateLabel();
        }

        private void UpdateJndRateLabel()
        {
            bool volt = ComboTag(CboJndUnit, "volt") == "volt";
            string unit = volt ? "V" : "%";

            if (double.TryParse(TxtJndStep.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double step) &&
                double.TryParse(TxtJndInterval.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double ms) &&
                step > 0 && ms > 0)
            {
                double rate = step / (ms / 1000.0);
                TxtJndRate.Text = $"Rate: {step:F3} {unit} / {ms:F0} ms = {rate:F2} {unit}/s";
            }
            else
            {
                TxtJndRate.Text = "Rate: ---";
            }
        }

        private int[] GetJndValves()
        {
            var list = new List<int>(5);
            if (ChkJndA.IsChecked == true) list.Add(0);
            if (ChkJndB.IsChecked == true) list.Add(1);
            if (ChkJndC.IsChecked == true) list.Add(2);
            if (ChkJndD.IsChecked == true) list.Add(3);
            if (ChkJndE.IsChecked == true) list.Add(4);
            return list.ToArray();
        }

        private bool TryParseJnd(
            out double start,
            out double end,
            out double step,
            out double intervalMs,
            out bool volt,
            out string error)
        {
            start = end = step = 0.0;
            intervalMs = 200.0;
            volt = ComboTag(CboJndUnit, "volt") == "volt";
            error = "";
            double max = MaxUnitValue(volt);
            string unit = volt ? "V" : "%";

            if (!double.TryParse(TxtJndStart.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out start) ||
                start < 0.0 || start > max)
            {
                error = $"Start value must be 0..{max:F2} {unit}.";
                return false;
            }
            if (!double.TryParse(TxtJndEnd.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out end) ||
                end < 0.0 || end > max)
            {
                error = $"End value must be 0..{max:F2} {unit}.";
                return false;
            }
            if (!double.TryParse(TxtJndStep.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out step) ||
                step <= 0.0)
            {
                error = "Step must be greater than zero.";
                return false;
            }
            if (!double.TryParse(TxtJndInterval.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out intervalMs) ||
                intervalMs < 20.0 || intervalMs > 5000.0)
            {
                error = "Step interval must be 20..5000 ms.";
                return false;
            }

            bool up = ComboTag(CboJndDirection, "inc") == "inc";
            if (up && end <= start)
            {
                error = "For an increasing ramp the end value must be above the start value.";
                return false;
            }
            if (!up && end >= start)
            {
                error = "For a decreasing ramp the end value must be below the start value.";
                return false;
            }
            return true;
        }

        private void OnJndStartClick(object sender, RoutedEventArgs e)
        {
            if (_motor?.Snapshot().Connected != true)
            {
                MessageBox.Show(this, "Connect the STM32 link first.", "Not Connected",
                    MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            if (!TryParseJnd(out double start, out double end, out double step,
                             out double intervalMs, out bool volt, out string error))
            {
                MessageBox.Show(this, error, "Invalid JND Parameters", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            int[] valves = GetJndValves();
            if (valves.Length == 0)
            {
                MessageBox.Show(this, "Select at least one valve (A..E).", "No Valve Selected",
                    MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            if (ChkStream.IsChecked != true)
            {
                ChkStream.IsChecked = true;
            }
            SyncStreamer(true);

            _jndVolt = volt;
            _jndRampUp = ComboTag(CboJndDirection, "inc") == "inc";
            _jndStartValue = start;
            _jndEndValue = end;
            _jndStep = step;
            _jndCurrent = start;
            _jndValveIdx = valves;
            _jndStartedAt = DateTime.Now;

            if (ChkZeroOthersJnd.IsChecked == true)
            {
                for (int i = 0; i < 5; i++)
                {
                    if (!valves.Contains(i)) SetValveByte(i, 0);
                }
            }

            double byteValue = ByteFromValue(start, volt);
            foreach (int idx in valves) SetValveByte(idx, byteValue);

            _jndRunning = true;
            _jndTimer.Interval = TimeSpan.FromMilliseconds(intervalMs);
            _jndTimer.Start();

            BtnJndStart.IsEnabled = false;
            BtnJndStop.IsEnabled = true;
            BtnJndDetect.IsEnabled = true;

            string unit = volt ? "V" : "%";
            string names = string.Join(", ", valves.Select(i => ValveDefs[i].Name));
            TxtJndStatus.Text =
                $"Ramping {(_jndRampUp ? "up" : "down")} {FormatJnd(start, volt)} → {FormatJnd(end, volt)} {unit}, " +
                $"step {FormatJnd(step, volt)} {unit} every {intervalMs:F0} ms on valve(s) {names}.";
        }

        private void OnJndTick(object? sender, EventArgs e)
        {
            if (!_jndRunning) return;

            double next = _jndCurrent + (_jndRampUp ? _jndStep : -_jndStep);
            bool reachedEnd = _jndRampUp ? next >= _jndEndValue : next <= _jndEndValue;
            if (reachedEnd) next = _jndEndValue;
            _jndCurrent = next;

            double byteValue = ByteFromValue(next, _jndVolt);
            foreach (int idx in _jndValveIdx) SetValveByte(idx, byteValue);

            double elapsed = (DateTime.Now - _jndStartedAt).TotalSeconds;
            double delta = Math.Abs(next - _jndStartValue);
            string unit = _jndVolt ? "V" : "%";
            TxtJndStatus.Text =
                $"Ramping {(_jndRampUp ? "up ↑" : "down ↓")}: {FormatJnd(next, _jndVolt)} {unit} | " +
                $"Δ from start {FormatJnd(delta, _jndVolt)} {unit} | {elapsed:F1} s";

            if (reachedEnd)
            {
                StopJndRamp($"Reached end value {FormatJnd(_jndEndValue, _jndVolt)} {unit} without a detection.");
            }
        }

        private void OnJndDetectClick(object sender, RoutedEventArgs e)
        {
            if (!_jndRunning) return;

            double stop = _jndCurrent;
            double delta = Math.Abs(stop - _jndStartValue);
            string unit = _jndVolt ? "V" : "%";

            RecordJndTrial(stop, delta);
            StopJndRamp($"Detected at {FormatJnd(stop, _jndVolt)} {unit}.  JND (Δ from start) = {FormatJnd(delta, _jndVolt)} {unit}.  Value held.");
        }

        private void OnJndStopClick(object sender, RoutedEventArgs e)
        {
            if (_jndRunning)
            {
                StopJndRamp("Stopped by the operator (trial not recorded).");
            }
        }

        private void StopJndRamp(string status)
        {
            _jndRunning = false;
            _jndTimer.Stop();
            BtnJndStart.IsEnabled = true;
            BtnJndStop.IsEnabled = false;
            BtnJndDetect.IsEnabled = false;
            TxtJndStatus.Text = status;
        }

        private void RecordJndTrial(double stop, double delta)
        {
            _jndTrialNo++;
            string valves = string.Join(string.Empty, _jndValveIdx.Select(i => ValveDefs[i].Name));
            _jndTrials.Insert(0, new JndTrial(
                _jndTrialNo,
                valves,
                _jndRampUp ? "up" : "down",
                _jndStartValue,
                stop,
                delta,
                _jndVolt ? "V" : "%",
                DateTime.Now.ToString("HH:mm:ss", CultureInfo.InvariantCulture)));
        }

        private void OnJndClearClick(object sender, RoutedEventArgs e)
        {
            _jndTrials.Clear();
            _jndTrialNo = 0;
        }

        private void OnPlotFilterChanged(object sender, RoutedEventArgs e)
        {
            DrawAdcPlot();
        }

        private void OnClearPlotClick(object sender, RoutedEventArgs e)
        {
            _adcHistory.Clear();
            DrawAdcPlot();
        }

        private void OnCanvasSizeChanged(object sender, SizeChangedEventArgs e)
        {
            DrawAdcPlot();
        }

        // ------------------------------------------------------------------
        // 30 FPS UI Refresh
        // ------------------------------------------------------------------

        private void OnUiTick(object? sender, EventArgs e)
        {
            var snap = _motor?.Snapshot();
            PanelAdc.Update(snap);
            PanelMapping.UpdateFromMotor(snap);

            bool connected = snap != null && snap.Connected;
            BtnPingEsp32.IsEnabled = connected;

            if (snap != null)
            {
                if (connected)
                {
                    TxtComStatus.Text = $"Connected ({_motor!.Port}, {snap.Firmware})";
                    TxtComStatus.Foreground = Brushes.ForestGreen;
                }
                else if (!string.IsNullOrEmpty(snap.Error))
                {
                    TxtComStatus.Text = $"Error: {snap.Error}";
                    TxtComStatus.Foreground = Brushes.Crimson;
                }

                if (snap.HapticPingPending)
                {
                    TxtPingResult.Text = "ESP32 ping: waiting...";
                    TxtPingResult.Foreground = Brushes.Gray;
                }
                else if (!string.IsNullOrEmpty(snap.HapticPing))
                {
                    TxtPingResult.Text = snap.HapticPing;
                    TxtPingResult.Foreground = snap.HapticPingOk ? Brushes.ForestGreen : Brushes.Crimson;
                }

                if (connected && snap.AdcAvailable && snap.AdcUpdated && snap.AdcChannels.Length >= 5)
                {
                    if (snap.AdcSeq != _lastAdcSeqSeen || _adcHistory.Count == 0)
                    {
                        _lastAdcSeqSeen = snap.AdcSeq;
                        double[] mv = new double[5];
                        for (int i = 0; i < 5; i++)
                            mv[i] = snap.AdcChannels[HapticConstants.GetAdcChannelForValve(i)] * 3300.0 / 4095.0;

                        _adcHistory.Add(new AdcPlotSample(_plotSw.Elapsed.TotalSeconds, mv));
                        if (_adcHistory.Count > 450)
                            _adcHistory.RemoveAt(0);

                        TxtAdcLatest.Text =
                            $"Latest mV: CH0={mv[0]:F1} | CH1={mv[1]:F1} | CH2={mv[2]:F1} | CH3={mv[3]:F1} | CH4={mv[4]:F1}";
                        DrawAdcPlot();
                    }
                }
            }

            SyncStreamer(connected);

            long sent, errs;
            double hz;
            byte[] wire;
            lock (_statsLock)
            {
                sent = _txSent;
                errs = _txErrors;
                hz = _txRateHz;
                wire = _lastWireFrame;
            }

            TxtTxStats.Text = _txThread != null
                ? $"TX: streaming ({sent} frames, {hz:F1} Hz, {errs} errors)"
                : $"TX: stopped ({sent} frames total, {errs} errors)";
            TxtWireFrame.Text = wire.Length > 0
                ? "Wire 0x300: " + BitConverter.ToString(wire).Replace("-", " ")
                : "Wire 0x300: ---";
        }

        private void DrawAdcPlot()
        {
            if (CanvasAdcPlot == null) return;
            CanvasAdcPlot.Children.Clear();

            double w = CanvasAdcPlot.ActualWidth;
            double h = CanvasAdcPlot.ActualHeight;
            if (w < 40 || h < 40 || _adcHistory.Count < 2) return;

            const double padL = 52, padR = 14, padT = 12, padB = 22;
            double pw = w - padL - padR;
            double ph = h - padT - padB;
            if (pw <= 10 || ph <= 10) return;

            bool[] show =
            {
                ChkPlot0.IsChecked == true,
                ChkPlot1.IsChecked == true,
                ChkPlot2.IsChecked == true,
                ChkPlot3.IsChecked == true,
                ChkPlot4.IsChecked == true,
            };

            double tMin = _adcHistory[0].TimeSec;
            double tMax = Math.Max(tMin + 0.1, _adcHistory[^1].TimeSec);

            double yMax = 500.0;
            foreach (var s in _adcHistory)
            {
                for (int c = 0; c < 5; c++)
                {
                    if (show[c]) yMax = Math.Max(yMax, s.Mv[c]);
                }
            }
            yMax = Math.Min(3300.0, Math.Ceiling(yMax / 250.0) * 250.0);

            for (int i = 0; i <= 4; i++)
            {
                double y = padT + ph * i / 4.0;
                CanvasAdcPlot.Children.Add(new Line
                {
                    X1 = padL,
                    Y1 = y,
                    X2 = padL + pw,
                    Y2 = y,
                    Stroke = new SolidColorBrush(Color.FromRgb(236, 236, 236)),
                    StrokeThickness = 1
                });
                double mv = yMax * (4 - i) / 4.0;
                AddPlotLabel($"{mv:F0} mV", 2, y - 7, Brushes.DimGray);
            }

            AddPlotLabel($"{tMin:F1} s", padL, padT + ph + 3, Brushes.DimGray);
            AddPlotLabel($"{tMax:F1} s", padL + pw - 42, padT + ph + 3, Brushes.DimGray);

            for (int c = 0; c < 5; c++)
            {
                if (!show[c]) continue;
                var poly = new Polyline { Stroke = AdcBrushes[c], StrokeThickness = 1.6 };
                foreach (var s in _adcHistory)
                {
                    double x = padL + (s.TimeSec - tMin) / (tMax - tMin) * pw;
                    double y = padT + (1.0 - Math.Clamp(s.Mv[c] / yMax, 0.0, 1.0)) * ph;
                    poly.Points.Add(new Point(x, y));
                }
                CanvasAdcPlot.Children.Add(poly);
            }
        }

        private void AddPlotLabel(string text, double x, double y, Brush color)
        {
            var tb = new TextBlock
            {
                Text = text,
                FontSize = 10,
                FontFamily = new FontFamily("Consolas"),
                Foreground = color
            };
            Canvas.SetLeft(tb, x);
            Canvas.SetTop(tb, y);
            CanvasAdcPlot.Children.Add(tb);
        }
    }
}
