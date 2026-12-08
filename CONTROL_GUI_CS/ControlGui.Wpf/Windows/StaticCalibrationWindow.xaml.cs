using System;
using System.Collections.Generic;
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
using Microsoft.Win32;

namespace ControlGui.Wpf.Windows
{
    public partial class StaticCalibrationWindow : Window
    {
        private readonly Func<MotorWorker?> _getMotor;
        private readonly Action<string> _log;
        private readonly DispatcherTimer _uiTimer;

        private StaticCalibrationRunner? _runner;
        private MotorWorker? _ownMotor;
        private int _activeMeasureCh = 0;
        private bool _uiReady = false;
        private bool _dbPathAuto = true;
        private bool _updatingDbPath = false;

        public StaticCalibrationWindow(Func<MotorWorker?> getMotor, Action<string>? log = null)
        {
            InitializeComponent();
            _getMotor = getMotor;
            _log = log ?? (_ => { });

            TxtDbPath.TextChanged += (_, _) =>
            {
                if (_uiReady && !_updatingDbPath) _dbPathAuto = false;
            };

            RefreshComPorts();
            _uiReady = true;
            UpdatePreview();
            SyncAutoDbPath();

            _uiTimer = new DispatcherTimer { Interval = TimeSpan.FromMilliseconds(50) };
            _uiTimer.Tick += OnUiTick;
            _uiTimer.Start();

            Closing += (_, _) =>
            {
                _uiTimer.Stop();
                _runner?.Stop();
                _runner?.Dispose();
                _runner = null;
                _ownMotor?.Shutdown();
                _ownMotor?.Dispose();
                _ownMotor = null;
            };
        }

        private MotorWorker? ResolveMotor()
        {
            var ext = _getMotor();
            if (ext != null && ext.Snapshot().Connected) return ext;
            return _ownMotor ?? ext;
        }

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

        private void OnRefreshCom(object sender, RoutedEventArgs e)
        {
            RefreshComPorts();
        }

        private void OnConnectComClick(object sender, RoutedEventArgs e)
        {
            if (_ownMotor != null)
            {
                _runner?.Stop();
                _runner?.Dispose();
                _runner = null;
                _ownMotor.Shutdown();
                _ownMotor.Dispose();
                _ownMotor = null;
                BtnStart.IsEnabled = true;
                BtnStop.IsEnabled = false;
                BtnConnectCom.Content = "Connect";
                TxtComStatus.Text = "Disconnected";
                TxtComStatus.Foreground = Brushes.Gray;
                return;
            }

            string? port = CboComPort.SelectedItem as string;
            if (string.IsNullOrWhiteSpace(port))
            {
                MessageBox.Show(this, "Select a COM port first.", "COM Port", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            _ownMotor = new MotorWorker(port, 1_000_000, _log, pollHz: 15.0);
            _ownMotor.Start();
            BtnConnectCom.Content = "Disconnect";
            TxtComStatus.Text = $"Connecting to {port}...";
            TxtComStatus.Foreground = Brushes.DarkOrange;
        }

        private void OnBrowseDb(object sender, RoutedEventArgs e)
        {
            var dlg = new SaveFileDialog
            {
                Filter = "SQLite Database (*.db)|*.db|All files (*.*)|*.*",
                FileName = System.IO.Path.GetFileName(TxtDbPath.Text),
                InitialDirectory = System.IO.Path.GetDirectoryName(System.IO.Path.GetFullPath(TxtDbPath.Text)) ?? ""
            };
            if (dlg.ShowDialog(this) == true)
            {
                TxtDbPath.Text = dlg.FileName;
            }
        }

        private void OnParamChanged(object sender, RoutedEventArgs e)
        {
            if (!_uiReady) return;
            UpdatePreview();
            SyncAutoDbPath();
        }

        private void SyncAutoDbPath()
        {
            if (!_dbPathAuto) return;
            int chIdx = CboChannel.SelectedItem is ComboBoxItem item && int.TryParse(item.Tag?.ToString(), out int c)
                ? Math.Clamp(c, 0, 4) : 0;
            string letter = HapticConstants.ValveLayout[chIdx].Name;
            _updatingDbPath = true;
            TxtDbPath.Text = System.IO.Path.Combine(
                "recordings",
                $"static_cal_valve{letter}_{DateTime.Now:yyyyMMdd_HHmmss}.db");
            _updatingDbPath = false;
        }

        private void OnParamTextChanged(object sender, TextChangedEventArgs e)
        {
            if (!_uiReady) return;
            UpdatePreview();
        }

        private void UpdatePreview()
        {
            if (TryParseConfig(out var cfg, out _))
            {
                var sched = StaticCalibrationRunner.BuildSchedule(cfg);
                double estSec = StaticCalibrationRunner.EstimateDurationSec(cfg);
                int upCount = sched.Count(s => s.Direction == "up");
                int downCount = sched.Count(s => s.Direction == "down");
                TxtSchedulePreview.Foreground = new SolidColorBrush(Color.FromRgb(97, 97, 97));
                TxtSchedulePreview.Text =
                    $"Est: {estSec:F1} s — {sched.Count} steps ({upCount} up / {downCount} down), " +
                    $"{cfg.Repeats} repeat(s), valve {cfg.ValveLetter}";
            }
            else
            {
                TxtSchedulePreview.Text = "Invalid parameters";
                TxtSchedulePreview.Foreground = Brushes.Crimson;
            }
        }

        private void OnStartClick(object sender, RoutedEventArgs e)
        {
            var motor = ResolveMotor();
            if (motor == null || !motor.Snapshot().Connected)
            {
                MessageBox.Show(this, "STM32 motor/USB link is not connected. Select a COM port above and click Connect.", "Not Connected",
                    MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            if (!TryParseConfig(out var cfg, out string err))
            {
                MessageBox.Show(this, err, "Invalid Parameters", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            if (File.Exists(System.IO.Path.GetFullPath(cfg.DbPath)))
            {
                string fresh = System.IO.Path.Combine(
                    System.IO.Path.GetDirectoryName(cfg.DbPath) ?? "recordings",
                    $"static_cal_valve{cfg.ValveLetter}_{DateTime.Now:yyyyMMdd_HHmmss}.db");
                _updatingDbPath = true;
                TxtDbPath.Text = fresh;
                _updatingDbPath = false;
                cfg = cfg with { DbPath = fresh };
            }

            _runner?.Dispose();
            _activeMeasureCh = cfg.ChannelIndex;
            cfg = cfg with { HapticMapping = motor.Snapshot().HapticMapping };

            _runner = new StaticCalibrationRunner(motor, cfg, _log);
            _runner.Start();

            BtnStart.IsEnabled = false;
            BtnStop.IsEnabled = true;
        }

        private void OnStopClick(object sender, RoutedEventArgs e)
        {
            _runner?.Stop();
            BtnStop.IsEnabled = false;
        }

        private bool TryParseConfig(out StaticCalibrationConfig cfg, out string error)
        {
            cfg = new StaticCalibrationConfig();
            error = "";

            int chIdx = Convert.ToInt32(((ComboBoxItem)CboChannel.SelectedItem).Tag);

            if (!double.TryParse(TxtUMin.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double uMin) || uMin < 0 || uMin > 100)
            {
                error = "u_min must be 0..100%.";
                return false;
            }
            if (!double.TryParse(TxtUMax.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double uMax) || uMax < 0 || uMax > 100)
            {
                error = "u_max must be 0..100%.";
                return false;
            }
            if (uMax <= uMin)
            {
                error = "u_max must be > u_min.";
                return false;
            }
            if (!double.TryParse(TxtStep.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double step) || step <= 0 || step > 100)
            {
                error = "Step must be > 0 and <= 100%.";
                return false;
            }
            if (!int.TryParse(TxtRepeats.Text, out int repeats) || repeats < 1 || repeats > 100)
            {
                error = "Repeats must be 1..100.";
                return false;
            }
            if (!double.TryParse(TxtSettle.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double settle) || settle < 0)
            {
                error = "Settle must be >= 0 s.";
                return false;
            }
            if (!double.TryParse(TxtHold.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double hold) || hold <= 0)
            {
                error = "Hold must be > 0 s.";
                return false;
            }
            if (!double.TryParse(TxtRateHz.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double rateHz) || rateHz < 5 || rateHz > 200)
            {
                error = "Sample Rate must be 5..200 Hz.";
                return false;
            }
            if (!byte.TryParse(TxtSpiPeriod.Text, out byte spiPeriod) || spiPeriod < 1)
            {
                error = "SPI Poll Period must be >= 1 ms.";
                return false;
            }
            if (!double.TryParse(TxtVref.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double vref) || vref <= 0)
            {
                error = "ADC Vref must be > 0 mV.";
                return false;
            }

            byte csIdx = Convert.ToByte(((ComboBoxItem)CboSpiCs.SelectedItem).Tag);

            string dbPath = TxtDbPath.Text.Trim();
            if (string.IsNullOrEmpty(dbPath))
            {
                string letter = HapticConstants.ValveLayout[Math.Clamp(chIdx, 0, 4)].Name;
                dbPath = System.IO.Path.Combine("recordings", $"static_cal_valve{letter}_{DateTime.Now:yyyyMMdd_HHmmss}.db");
                TxtDbPath.Text = dbPath;
            }

            cfg = new StaticCalibrationConfig
            {
                ChannelIndex = chIdx,
                UMinPercent = uMin,
                UMaxPercent = uMax,
                StepPercent = step,
                IncludeDownBranch = ChkDownBranch.IsChecked == true,
                Repeats = repeats,
                SettleSec = settle,
                HoldSec = hold,
                SampleRateHz = rateHz,
                SpiBusId = 1,
                SpiCsIdx = csIdx,
                SpiPeriodMs = spiPeriod,
                VrefMv = vref,
                ZeroInactiveChannels = ChkZeroOthers.IsChecked == true,
                DbPath = dbPath
            };
            return true;
        }

        private void OnUiTick(object? sender, EventArgs e)
        {
            var ext = _getMotor();
            if (ext != null && ext.Snapshot().Connected)
            {
                TxtComStatus.Text = $"Connected via MainWindow ({ext.Port})";
                TxtComStatus.Foreground = Brushes.ForestGreen;
                BtnConnectCom.IsEnabled = false;
            }
            else
            {
                BtnConnectCom.IsEnabled = true;
                if (_ownMotor != null)
                {
                    var ms = _ownMotor.Snapshot();
                    if (ms.Connected)
                    {
                        TxtComStatus.Text = $"Connected ({_ownMotor.Port}, {ms.Firmware})";
                        TxtComStatus.Foreground = Brushes.ForestGreen;
                    }
                    else if (!string.IsNullOrEmpty(ms.Error))
                    {
                        TxtComStatus.Text = $"Error: {ms.Error}";
                        TxtComStatus.Foreground = Brushes.Crimson;
                    }
                    else
                    {
                        TxtComStatus.Text = $"Connecting to {_ownMotor.Port}...";
                        TxtComStatus.Foreground = Brushes.DarkOrange;
                    }
                }
                else
                {
                    TxtComStatus.Text = "Not connected — select COM port and click Connect";
                    TxtComStatus.Foreground = Brushes.Gray;
                }
            }

            if (_runner == null) return;

            var samples = _runner.GetLiveSamples(2000);
            string adcLive = "";
            if (samples.Count > 0)
            {
                var mv = samples[^1].Mv;
                if (mv.Length >= 5)
                    adcLive = $"\nADC mV: [A:0]={mv[0]:F0}  [B:1]={mv[1]:F0}  [C:2]={mv[2]:F0}  [D:3]={mv[3]:F0}  [E:4]={mv[4]:F0}";
            }

            var st = _runner.GetStatus();
            ProgSweep.Value = st.Progress01;
            TxtStatus.Text =
                $"State: {st.State} | Step: {st.CurrentStep}/{st.TotalSteps} (u={st.CurrentUPct:F1}%)\n" +
                $"Samples: {st.SampleCount} | ReadErr: {st.ReadErrors} | Rate: {st.ActualRateHz:F1} Hz" +
                adcLive +
                (string.IsNullOrEmpty(st.Error) ? "" : $"\nError: {st.Error}");

            if (!st.Running)
            {
                BtnStart.IsEnabled = true;
                BtnStop.IsEnabled = false;
            }

            DrawTimePlot(samples);

            var summary = _runner.GetSummary();
            GridSummary.ItemsSource = summary;
            DrawHysteresisPlot(summary, st.ChannelIndex);
        }

        private void OnCanvasSizeChanged(object sender, SizeChangedEventArgs e)
        {
            if (_runner == null) return;
            DrawTimePlot(_runner.GetLiveSamples(2000));
            DrawHysteresisPlot(_runner.GetSummary(), _runner.GetStatus().ChannelIndex);
        }

        private void DrawTimePlot(List<StaticCalibrationSample> samples)
        {
            CanvasTime.Children.Clear();
            double w = CanvasTime.ActualWidth;
            double h = CanvasTime.ActualHeight;
            if (w < 40 || h < 40 || samples.Count < 2) return;

            const double padL = 44, padR = 44, padT = 12, padB = 22;
            double pw = w - padL - padR;
            double ph = h - padT - padB;
            if (pw <= 10 || ph <= 10) return;

            double tMin = samples[0].TimeSec;
            double tMax = Math.Max(tMin + 0.1, samples[^1].TimeSec);
            double mvMax = Math.Max(3300.0, samples.Max(s => _activeMeasureCh < s.Mv.Length ? s.Mv[_activeMeasureCh] : 0.0));

            for (int i = 0; i <= 4; i++)
            {
                double y = padT + ph * i / 4.0;
                CanvasTime.Children.Add(new Line
                {
                    X1 = padL, Y1 = y, X2 = padL + pw, Y2 = y,
                    Stroke = new SolidColorBrush(Color.FromRgb(235, 235, 235)),
                    StrokeThickness = 1
                });
            }

            var cmdLine = new Polyline { Stroke = Brushes.RoyalBlue, StrokeThickness = 1.6 };
            var adcLine = new Polyline { Stroke = Brushes.Crimson, StrokeThickness = 1.8 };
            var otherLines = new Polyline[5];
            var otherBrush = new SolidColorBrush(Color.FromRgb(195, 195, 195));
            for (int c = 0; c < 5; c++)
            {
                if (c != _activeMeasureCh)
                    otherLines[c] = new Polyline { Stroke = otherBrush, StrokeThickness = 0.9 };
            }

            foreach (var s in samples)
            {
                double x = padL + (s.TimeSec - tMin) / (tMax - tMin) * pw;
                double yCmd = padT + (1.0 - Math.Clamp(s.UPct / 100.0, 0.0, 1.0)) * ph;
                cmdLine.Points.Add(new Point(x, yCmd));

                for (int c = 0; c < 5; c++)
                {
                    double mvC = c < s.Mv.Length ? s.Mv[c] : 0.0;
                    double yC = padT + (1.0 - Math.Clamp(mvC / mvMax, 0.0, 1.0)) * ph;
                    if (c == _activeMeasureCh)
                        adcLine.Points.Add(new Point(x, yC));
                    else
                        otherLines[c].Points.Add(new Point(x, yC));
                }
            }

            for (int c = 0; c < 5; c++)
            {
                if (otherLines[c] != null) CanvasTime.Children.Add(otherLines[c]);
            }
            CanvasTime.Children.Add(cmdLine);
            CanvasTime.Children.Add(adcLine);

            AddLabel(CanvasTime, "100%", 4, padT - 4, Brushes.RoyalBlue);
            AddLabel(CanvasTime, "0%", 4, padT + ph - 10, Brushes.RoyalBlue);
            AddLabel(CanvasTime, $"{mvMax:F0} mV", padL + pw + 4, padT - 4, Brushes.Crimson);
            AddLabel(CanvasTime, "0 mV", padL + pw + 4, padT + ph - 10, Brushes.Crimson);
        }

        private void DrawHysteresisPlot(List<CalibrationSummaryRow> rows, int channel)
        {
            CanvasHyst.Children.Clear();
            double w = CanvasHyst.ActualWidth;
            double h = CanvasHyst.ActualHeight;
            if (w < 40 || h < 40) return;

            const double padL = 50, padR = 20, padT = 12, padB = 24;
            double pw = w - padL - padR;
            double ph = h - padT - padB;
            if (pw <= 10 || ph <= 10) return;

            double uMin = 0.0, uMax = 100.0;
            double mvMax = 3300.0;
            if (rows.Count > 0)
            {
                uMin = Math.Floor(rows.Min(r => r.UPct));
                uMax = Math.Ceiling(rows.Max(r => r.UPct));
                if (uMax - uMin < 1) uMax = uMin + 1;
                mvMax = Math.Max(1.0, Math.Ceiling(rows.Max(r => r.MeanMv + r.StdMv) / 100.0) * 100.0);
            }

            // Axes frame + grid
            for (int i = 0; i <= 4; i++)
            {
                double y = padT + ph * i / 4.0;
                CanvasHyst.Children.Add(new Line
                {
                    X1 = padL, Y1 = y, X2 = padL + pw, Y2 = y,
                    Stroke = new SolidColorBrush(Color.FromRgb(235, 235, 235)),
                    StrokeThickness = 1
                });
                double mv = mvMax - (mvMax / 4.0) * i;
                AddLabel(CanvasHyst, $"{mv:F0}", 4, y - 7, Brushes.Gray);
            }

            double XOf(double u) => padL + (u - uMin) / (uMax - uMin) * pw;
            double YOf(double mv) => padT + (1.0 - Math.Clamp(mv / mvMax, 0.0, 1.0)) * ph;

            var up = rows.Where(r => r.Direction == "up").OrderBy(r => r.UPct).ToList();
            var down = rows.Where(r => r.Direction == "down").OrderBy(r => r.UPct).ToList();

            var upLine = new Polyline { Stroke = Brushes.Teal, StrokeThickness = 2.0 };
            var downLine = new Polyline { Stroke = Brushes.Teal, StrokeThickness = 1.8, StrokeDashArray = new DoubleCollection { 5, 3 } };

            foreach (var r in up)
            {
                double x = XOf(r.UPct);
                double y = YOf(r.MeanMv);
                upLine.Points.Add(new Point(x, y));
                DrawErrorBar(x, YOf(r.MeanMv - r.StdMv), YOf(r.MeanMv + r.StdMv), Brushes.Teal);
            }
            foreach (var r in down)
            {
                double x = XOf(r.UPct);
                double y = YOf(r.MeanMv);
                downLine.Points.Add(new Point(x, y));
                DrawErrorBar(x, YOf(r.MeanMv - r.StdMv), YOf(r.MeanMv + r.StdMv), Brushes.Gray);
            }

            if (up.Count > 0) CanvasHyst.Children.Add(upLine);
            if (down.Count > 0) CanvasHyst.Children.Add(downLine);

            // u (%) axis labels
            for (int i = 0; i <= 4; i++)
            {
                double u = uMin + (uMax - uMin) * i / 4.0;
                double x = XOf(u);
                AddLabel(CanvasHyst, $"{u:F0}%", x - 10, padT + ph + 4, Brushes.DimGray);
                CanvasHyst.Children.Add(new Line
                {
                    X1 = x, Y1 = padT, X2 = x, Y2 = padT + ph,
                    Stroke = new SolidColorBrush(Color.FromRgb(242, 242, 242)),
                    StrokeThickness = 1
                });
            }

            AddLabel(CanvasHyst, "mV", 4, padT - 10, Brushes.Gray);
        }

        private void DrawErrorBar(double x, double yLow, double yHigh, Brush color)
        {
            if (Math.Abs(yHigh - yLow) < 0.5) return;
            CanvasHyst.Children.Add(new Line
            {
                X1 = x, Y1 = yLow, X2 = x, Y2 = yHigh,
                Stroke = color,
                StrokeThickness = 1
            });
            const double capHalf = 3;
            CanvasHyst.Children.Add(new Line { X1 = x - capHalf, Y1 = yLow, X2 = x + capHalf, Y2 = yLow, Stroke = color, StrokeThickness = 1 });
            CanvasHyst.Children.Add(new Line { X1 = x - capHalf, Y1 = yHigh, X2 = x + capHalf, Y2 = yHigh, Stroke = color, StrokeThickness = 1 });
        }

        private static void AddLabel(Canvas canvas, string text, double x, double y, Brush color)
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
            canvas.Children.Add(tb);
        }
    }
}
