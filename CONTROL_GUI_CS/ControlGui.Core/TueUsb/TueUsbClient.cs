using System;
using System.Buffers.Binary;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO.Ports;
using System.Threading;

namespace ControlGui.Core.TueUsb
{
    public class TueUsbException : Exception
    {
        public ErrorCode Code { get; }

        public TueUsbException(ErrorCode code, string message = "")
            : base($"MCU error [{code}] (0x{(byte)code:X2}): {(string.IsNullOrEmpty(message) ? code.Describe() : message)}")
        {
            Code = code;
        }
    }

    public interface ISerialPortTransport : IDisposable
    {
        bool IsOpen { get; }
        int BytesToRead { get; }
        void Open();
        void Close();
        int Read(byte[] buffer, int offset, int count);
        void Write(byte[] buffer, int offset, int count);
        void DiscardInBuffer();
    }

    public class SystemSerialPortTransport : ISerialPortTransport
    {
        private readonly SerialPort _port;

        public SystemSerialPortTransport(string portName, int baudRate, int readTimeoutMs = 500, int writeTimeoutMs = 500)
        {
            _port = new SerialPort(portName, baudRate, Parity.None, 8, StopBits.One)
            {
                ReadTimeout = readTimeoutMs,
                WriteTimeout = writeTimeoutMs,
                DtrEnable = false,
                RtsEnable = false,
                Handshake = Handshake.None
            };
        }

        public bool IsOpen => _port.IsOpen;
        public int BytesToRead => _port.BytesToRead;
        public void Open()
        {
            _port.Open();
            try
            {
                _port.DiscardInBuffer();
                _port.DiscardOutBuffer();
            }
            catch { }
        }
        public void Close() => _port.Close();
        public int Read(byte[] buffer, int offset, int count) => _port.Read(buffer, offset, count);
        public void Write(byte[] buffer, int offset, int count)
        {
            _port.Write(buffer, offset, count);
            try { _port.BaseStream.Flush(); } catch { }
        }
        public void DiscardInBuffer() => _port.DiscardInBuffer();
        public void Dispose() => _port.Dispose();
    }

    public class TueUsbClient : IDisposable
    {
        private readonly object _lock = new object();
        private readonly FrameParser _parser = new FrameParser();
        private byte _seq = 0;
        private ISerialPortTransport? _transport;
        private bool _isConnected = false;

        public string Port { get; set; }
        public int BaudRate { get; set; }
        public double TimeoutSeconds { get; set; }
        public bool Mock { get; set; }

        // Mock state
        private int _mockPosXUm = 0;
        private int _mockPosYUm = 0;
        private int _mockPosZUm = 0;
        private bool _mockStepperEnabled = true;
        private byte _mockLedState = 0;
        private readonly Stopwatch _mockUptime = Stopwatch.StartNew();
        private readonly Dictionary<byte, short> _mockServoPos = new() { { 1, 2048 }, { 2, 2048 } };

        // SPI ADC feedback mock state
        private byte _mockAdcSeq = 0;
        private byte _mockAdcStatus = 0x01;
        private byte _mockAdcEnabled = 1;
        private byte _mockAdcBus = 1;
        private byte _mockAdcCs = 0;
        private byte _mockAdcPeriod = 10;
        private ushort _mockAdcRxOk = 0;
        private ushort _mockAdcCrcErr = 0;
        private uint _mockAdcTotal = 0;

        // Simulated 2nd-order pneumatic plant (fc ≈ 4.5 Hz) when 0x300 haptic commands are driven in mock mode
        private bool _mockHapticDriven = false;
        private readonly double[] _mockHapticTargetPct = new double[5];
        private readonly double[] _mockPlantY = new double[5];
        private readonly double[] _mockPlantV = new double[5];
        private double _mockPlantLastT = -1.0;

        // Simulated ESP32 force->voltage mapping config (0x304 / 0x305)
        private ushort _mockMapVMinMv = 700;
        private ushort _mockMapVMaxMv = 2200;
        private ushort _mockMapFThreshCn = 20;
        private ushort _mockMapFRatedCn = 2000;
        private bool _mockMapSavedEeprom = false;

        public Action<Frame>? OnTx { get; set; }
        public Action<Frame>? OnRx { get; set; }
        public Action<Frame>? OnAsync { get; set; }

        public TueUsbClient(string? port = null, int baudrate = 1000000, double timeout = 0.5, bool mock = false)
        {
            Port = port ?? "";
            BaudRate = baudrate;
            TimeoutSeconds = timeout;
            Mock = mock;
        }

        public void SetCustomTransport(ISerialPortTransport transport)
        {
            lock (_lock)
            {
                _transport = transport;
            }
        }

        public static string[] ListPorts()
        {
            try
            {
                return SerialPort.GetPortNames();
            }
            catch
            {
                return new[] { "MOCK_PORT" };
            }
        }

        public void Connect(string? port = null)
        {
            if (port != null) Port = port;

            lock (_lock)
            {
                if (_isConnected) return;

                if (Mock || Port == "MOCK_PORT" || string.IsNullOrEmpty(Port))
                {
                    Mock = true;
                    _isConnected = true;
                    return;
                }

                if (_transport == null)
                {
                    _transport = new SystemSerialPortTransport(Port, BaudRate, (int)(TimeoutSeconds * 1000), (int)(TimeoutSeconds * 1000));
                }

                if (!_transport.IsOpen)
                {
                    _transport.Open();
                    Thread.Sleep(50);
                }

                _parser.Reset();
                _isConnected = true;
            }
        }

        public void Disconnect()
        {
            lock (_lock)
            {
                if (!_isConnected) return;
                try
                {
                    _transport?.Close();
                }
                catch { }
                _transport = null;
                _isConnected = false;
            }
        }

        public bool IsConnected => _isConnected;

        private byte NextSeq()
        {
            return _seq++;
        }

        public Frame Transact(Frame req, double? timeoutSec = null)
        {
            double timeout = timeoutSec ?? TimeoutSeconds;

            lock (_lock)
            {
                if (!_isConnected)
                    throw new InvalidOperationException("TueUsbClient is not connected");

                req.Seq = NextSeq();
                req.Crc = null; // Recompute fresh CRC for the updated sequence number
                OnTx?.Invoke(req);

                if (Mock)
                {
                    var mockResponses = SimulateMockResponse(req);
                    foreach (var resp in mockResponses)
                    {
                        OnRx?.Invoke(resp);
                    }
                    if (mockResponses.Count > 0)
                    {
                        var last = mockResponses[0];
                        if (last.Type == FrameType.RespErr)
                        {
                            var err = last.Payload.Length > 0 ? (ErrorCode)last.Payload[0] : ErrorCode.ErrInternal;
                            throw new TueUsbException(err);
                        }
                        return last;
                    }
                    throw new TimeoutException("Mock response generation failed");
                }

                if (_transport == null || !_transport.IsOpen)
                    throw new InvalidOperationException("Serial transport is unavailable or closed");

                _transport.DiscardInBuffer();
                byte[] rawReq = req.ToBytes();
                _transport.Write(rawReq, 0, rawReq.Length);

                // Receive loop
                var sw = Stopwatch.StartNew();
                byte[] rxBuf = new byte[64];
                _parser.Reset();

                while (sw.Elapsed.TotalSeconds < timeout)
                {
                    int bytesAvailable = _transport.BytesToRead;
                    if (bytesAvailable > 0)
                    {
                        int readCount = _transport.Read(rxBuf, 0, Math.Min(bytesAvailable, rxBuf.Length));
                        for (int i = 0; i < readCount; i++)
                        {
                            var completedFrame = _parser.FeedByte(rxBuf[i]);
                            if (completedFrame != null)
                            {
                                OnRx?.Invoke(completedFrame);
                                if (completedFrame.Type == FrameType.Async)
                                {
                                    OnAsync?.Invoke(completedFrame);
                                    continue;
                                }

                                if (completedFrame.Seq == req.Seq && (completedFrame.CanId == req.CanId || completedFrame.Type == FrameType.RespErr))
                                {
                                    if (completedFrame.Type == FrameType.RespErr)
                                    {
                                        ErrorCode errCode = completedFrame.Payload.Length > 0
                                            ? (ErrorCode)completedFrame.Payload[0]
                                            : ErrorCode.ErrInternal;
                                        throw new TueUsbException(errCode);
                                    }
                                    return completedFrame;
                                }
                            }
                        }
                    }
                    else
                    {
                        Thread.Sleep(1);
                    }
                }

                throw new TimeoutException($"Transaction timed out after {timeout:F2}s for CanId 0x{req.CanId:X3}");
            }
        }

        public (Frame first, Frame second) TransactDual(Frame req, double? timeoutSec = null)
        {
            double timeout = timeoutSec ?? TimeoutSeconds;

            lock (_lock)
            {
                if (!_isConnected)
                    throw new InvalidOperationException("TueUsbClient is not connected");

                req.Seq = NextSeq();
                req.Crc = null;
                OnTx?.Invoke(req);

                if (Mock)
                {
                    var mockResponses = SimulateMockResponse(req);
                    foreach (var resp in mockResponses)
                    {
                        OnRx?.Invoke(resp);
                    }
                    if (mockResponses.Count >= 2)
                    {
                        return (mockResponses[0], mockResponses[1]);
                    }
                    throw new TimeoutException("Mock dual response generation failed");
                }

                if (_transport == null || !_transport.IsOpen)
                    throw new InvalidOperationException("Serial transport is unavailable or closed");

                _transport.DiscardInBuffer();
                byte[] rawReq = req.ToBytes();
                _transport.Write(rawReq, 0, rawReq.Length);

                // Receive loop: collect 2 frames with matching seq
                var sw = Stopwatch.StartNew();
                byte[] rxBuf = new byte[64];
                _parser.Reset();
                var collected = new List<Frame>();

                while (sw.Elapsed.TotalSeconds < timeout)
                {
                    int bytesAvailable = _transport.BytesToRead;
                    if (bytesAvailable > 0)
                    {
                        int readCount = _transport.Read(rxBuf, 0, Math.Min(bytesAvailable, rxBuf.Length));
                        for (int i = 0; i < readCount; i++)
                        {
                            var completedFrame = _parser.FeedByte(rxBuf[i]);
                            if (completedFrame != null)
                            {
                                OnRx?.Invoke(completedFrame);
                                if (completedFrame.Type == FrameType.Async)
                                {
                                    OnAsync?.Invoke(completedFrame);
                                    continue;
                                }

                                if (completedFrame.Seq == req.Seq)
                                {
                                    if (completedFrame.Type == FrameType.RespErr)
                                    {
                                        ErrorCode errCode = completedFrame.Payload.Length > 0
                                            ? (ErrorCode)completedFrame.Payload[0]
                                            : ErrorCode.ErrInternal;
                                        throw new TueUsbException(errCode);
                                    }

                                    collected.Add(completedFrame);
                                    if (collected.Count >= 2)
                                    {
                                        Frame dyn = collected.Find(f => f.CanId == CanId.ServoFbDynamics) ?? collected[0];
                                        Frame hlt = collected.Find(f => f.CanId == CanId.ServoFbHealth) ?? collected[1];
                                        return (dyn, hlt);
                                    }
                                }
                            }
                        }
                    }
                    else
                    {
                        Thread.Sleep(1);
                    }
                }

                throw new TimeoutException($"Dual transaction timed out (got {collected.Count}/2 frames) for CanId 0x{req.CanId:X3} SEQ={req.Seq}");
            }
        }

        public void UpdateMockHapticCommand(byte[] payload)
        {
            if (!Mock || payload == null || payload.Length < 5) return;
            lock (_lock)
            {
                double tNow = _mockUptime.Elapsed.TotalSeconds;
                if (_mockHapticDriven)
                    AdvanceMockPlantLocked(tNow);
                else
                    _mockPlantLastT = tNow;

                for (int i = 0; i < 5; i++)
                {
                    double target = payload[i] * 100.0 / 255.0;
                    if (!_mockHapticDriven)
                    {
                        _mockPlantY[i] = target;
                        _mockPlantV[i] = 0.0;
                    }
                    _mockHapticTargetPct[i] = target;
                }
                _mockHapticDriven = true;
            }
        }

        private void AdvanceMockPlantLocked(double tNow)
        {
            if (_mockPlantLastT < 0.0)
            {
                _mockPlantLastT = tNow;
                return;
            }
            double dtTotal = Math.Clamp(tNow - _mockPlantLastT, 0.0, 0.2);
            _mockPlantLastT = tNow;
            if (dtTotal <= 1e-6) return;

            const double wn = 2.0 * Math.PI * 4.5;
            const double zeta = 0.70;
            int subSteps = Math.Max(1, (int)Math.Ceiling(dtTotal / 0.0005));
            double dt = dtTotal / subSteps;

            for (int s = 0; s < subSteps; s++)
            {
                for (int i = 0; i < 5; i++)
                {
                    double a = wn * wn * (_mockHapticTargetPct[i] - _mockPlantY[i]) - 2.0 * zeta * wn * _mockPlantV[i];
                    _mockPlantV[i] += a * dt;
                    _mockPlantY[i] += _mockPlantV[i] * dt;
                }
            }
        }

        private ushort[] BuildMockAdcChannels()
        {
            double t = _mockUptime.Elapsed.TotalSeconds;
            var ch = new ushort[5];
            if (_mockHapticDriven)
            {
                AdvanceMockPlantLocked(t);
                for (int i = 0; i < 5; i++)
                {
                    // Map 0..100% chamber pressure response to 500..2900 mV (12-bit 3300 mV ADC)
                    // placed on the physical STM32-Slave ADC channel wired to valve i.
                    double mv = 500.0 + 24.0 * _mockPlantY[i];
                    int physCh = Haptic.HapticConstants.GetAdcChannelForValve(i);
                    ch[physCh] = (ushort)Math.Clamp((int)Math.Round(mv * 4095.0 / 3300.0), 0, 4095);
                }
                return ch;
            }

            for (int i = 0; i < 5; i++)
            {
                ch[i] = (ushort)Math.Clamp((int)(2048 + 1800 * Math.Sin(t * 0.8 + i * 0.9)), 0, 4095);
            }
            return ch;
        }

        private static void WriteUInt16(byte[] buffer, int offset, ushort value)
        {
            BinaryPrimitives.WriteUInt16LittleEndian(buffer.AsSpan(offset, 2), value);
        }

        private List<Frame> SimulateMockResponse(Frame req)
        {
            var res = new List<Frame>();
            uint id = req.CanId;
            byte seq = req.Seq;
            byte[] p = req.Payload;

            if (id == CanId.SysPing)
            {
                byte[] token = p.Length >= 4 ? p : new byte[4];
                res.Add(new Frame(FrameType.RespOk, id, token, seq));
            }
            else if (id == CanId.SysInfo)
            {
                byte[] payload = new byte[8];
                payload[0] = 1; payload[1] = 1; payload[2] = 1; payload[3] = 0;
                res.Add(new Frame(FrameType.RespOk, id, payload, seq));
            }
            else if (id == CanId.SysUidPart1)
            {
                byte[] payload = new byte[8];
                BinaryPrimitives.WriteUInt32LittleEndian(payload.AsSpan(0, 4), 0x11223344);
                BinaryPrimitives.WriteUInt32LittleEndian(payload.AsSpan(4, 4), 0x55667788);
                res.Add(new Frame(FrameType.RespOk, id, payload, seq));
            }
            else if (id == CanId.SysUidPart2)
            {
                byte[] payload = new byte[4];
                BinaryPrimitives.WriteUInt32LittleEndian(payload, 0x99AABBCC);
                res.Add(new Frame(FrameType.RespOk, id, payload, seq));
            }
            else if (id == CanId.SysUptime)
            {
                byte[] payload = new byte[4];
                BinaryPrimitives.WriteUInt32LittleEndian(payload, (uint)_mockUptime.ElapsedMilliseconds);
                res.Add(new Frame(FrameType.RespOk, id, payload, seq));
            }
            else if (id == CanId.SysLedCtrl)
            {
                byte led = p.Length > 0 ? p[0] : (byte)0;
                byte state = p.Length > 1 ? p[1] : (byte)0;
                if (state == 2) _mockLedState = (byte)(_mockLedState == 1 ? 0 : 1);
                else if (state <= 1) _mockLedState = state;
                res.Add(new Frame(FrameType.RespOk, id, new byte[] { led, _mockLedState }, seq));
            }
            else if (id == CanId.SysReset || id == CanId.SysEcho)
            {
                res.Add(new Frame(FrameType.RespOk, id, p, seq));
            }
            else if (id == CanId.HapticPing)
            {
                byte token = p.Length > 0 ? p[0] : (byte)0;
                byte[] payload = new byte[] { token, 1, 1, 0, 1, 0, 0, 0 };
                res.Add(new Frame(FrameType.RespOk, id, payload, seq));
            }
            else if (id == CanId.HapticDiag)
            {
                byte[] payload = new byte[] { 0x0B, 0, 0, 0, 0, 0, 0, 0 };
                res.Add(new Frame(FrameType.RespOk, id, payload, seq));
            }
            else if (id == CanId.HapticSetCfg)
            {
                if (p.Length >= 8)
                {
                    ushort raw0 = BinaryPrimitives.ReadUInt16LittleEndian(p.AsSpan(0, 2));
                    bool save = (raw0 & 0x8000) != 0;
                    ushort vmin = (ushort)Math.Clamp((int)(raw0 & 0x7FFF), 0, 3300);
                    ushort vmax = (ushort)Math.Clamp((int)BinaryPrimitives.ReadUInt16LittleEndian(p.AsSpan(2, 2)), vmin, 3300);
                    ushort fth  = (ushort)Math.Clamp((int)BinaryPrimitives.ReadUInt16LittleEndian(p.AsSpan(4, 2)), 0, 2500);
                    ushort frat = (ushort)Math.Clamp((int)BinaryPrimitives.ReadUInt16LittleEndian(p.AsSpan(6, 2)), fth + 10, 2550);
                    _mockMapVMinMv = vmin;
                    _mockMapVMaxMv = vmax;
                    _mockMapFThreshCn = fth;
                    _mockMapFRatedCn = frat;
                    if (save) _mockMapSavedEeprom = true;
                }
                res.Add(new Frame(FrameType.RespOk, id, BuildMockMappingPayload(), seq));
            }
            else if (id == CanId.HapticGetCfg)
            {
                res.Add(new Frame(FrameType.RespOk, id, BuildMockMappingPayload(), seq));
            }
            else if (id == CanId.StepGetInfo)
            {
                byte[] payload = new byte[8];
                BinaryPrimitives.WriteUInt16LittleEndian(payload.AsSpan(0, 2), 80);
                BinaryPrimitives.WriteUInt16LittleEndian(payload.AsSpan(2, 2), 400);
                BinaryPrimitives.WriteUInt16LittleEndian(payload.AsSpan(4, 2), 50);
                BinaryPrimitives.WriteUInt16LittleEndian(payload.AsSpan(6, 2), 4000);
                res.Add(new Frame(FrameType.RespOk, id, payload, seq));
            }
            else if (id == CanId.StepGetStatus)
            {
                res.Add(new Frame(FrameType.RespOk, id, new byte[] { 0, (byte)(_mockStepperEnabled ? 1 : 0), 0, 0 }, seq));
            }
            else if (id == CanId.StepEnable)
            {
                if (p.Length > 0 && p[0] != 0xFF) _mockStepperEnabled = (p[0] != 0);
                res.Add(new Frame(FrameType.RespOk, id, new byte[] { (byte)(_mockStepperEnabled ? 1 : 0) }, seq));
            }
            else if (id == CanId.StepGetPosXY || id == CanId.StepGetTgtXY)
            {
                byte[] payload = new byte[8];
                BinaryPrimitives.WriteInt32LittleEndian(payload.AsSpan(0, 4), _mockPosXUm);
                BinaryPrimitives.WriteInt32LittleEndian(payload.AsSpan(4, 4), _mockPosYUm);
                res.Add(new Frame(FrameType.RespOk, id, payload, seq));
            }
            else if (id == CanId.StepGetPosZ || id == CanId.StepGetTgtZ)
            {
                byte[] payload = new byte[4];
                BinaryPrimitives.WriteInt32LittleEndian(payload, _mockPosZUm);
                res.Add(new Frame(FrameType.RespOk, id, payload, seq));
            }
            else if (id == CanId.StepSetposXY || id == CanId.StepMoveXY)
            {
                if (p.Length >= 8)
                {
                    _mockPosXUm = BinaryPrimitives.ReadInt32LittleEndian(p.AsSpan(0, 4));
                    _mockPosYUm = BinaryPrimitives.ReadInt32LittleEndian(p.AsSpan(4, 4));
                }
                res.Add(new Frame(FrameType.RespOk, id, p, seq));
            }
            else if (id == CanId.StepSetposZ || id == CanId.StepMoveZ)
            {
                if (p.Length >= 4)
                {
                    _mockPosZUm = BinaryPrimitives.ReadInt32LittleEndian(p.AsSpan(0, 4));
                }
                res.Add(new Frame(FrameType.RespOk, id, p, seq));
            }
            else if (id == CanId.StepMoveCoords)
            {
                if (p.Length >= 8)
                {
                    _mockPosXUm = BinaryPrimitives.ReadInt32LittleEndian(p.AsSpan(0, 4));
                    _mockPosYUm = BinaryPrimitives.ReadInt32LittleEndian(p.AsSpan(4, 4));
                }
                res.Add(new Frame(FrameType.RespOk, id, new byte[] { 1, 0 }, seq));
            }
            else if (id == CanId.StepMoveExec)
            {
                if (p.Length >= 4)
                {
                    _mockPosZUm = BinaryPrimitives.ReadInt32LittleEndian(p.AsSpan(0, 4));
                }
                byte[] payload = new byte[8];
                BinaryPrimitives.WriteInt32LittleEndian(payload.AsSpan(0, 4), _mockPosXUm);
                BinaryPrimitives.WriteInt32LittleEndian(payload.AsSpan(4, 4), _mockPosYUm);
                res.Add(new Frame(FrameType.RespOk, id, payload, seq));
            }
            else if (id == CanId.StepJogXY || id == CanId.StepJogZ || id == CanId.StepStop || id == CanId.StepAbort)
            {
                res.Add(new Frame(FrameType.RespOk, id, new byte[] { 1 }, seq));
            }
            else if (id == CanId.ServoPing)
            {
                byte sid = p.Length > 0 ? p[0] : (byte)1;
                res.Add(new Frame(FrameType.RespOk, id, new byte[] { sid, 0 }, seq));
            }
            else if (id == CanId.ServoSetPos)
            {
                byte sid = p.Length > 0 ? p[0] : (byte)1;
                short pos = p.Length >= 4 ? BinaryPrimitives.ReadInt16LittleEndian(p.AsSpan(2, 2)) : (short)2048;
                _mockServoPos[sid] = pos;
                res.Add(new Frame(FrameType.RespOk, id, p, seq));
            }
            else if (id == CanId.ServoGetPos)
            {
                byte sid = p.Length > 0 ? p[0] : (byte)1;
                short pos = _mockServoPos.TryGetValue(sid, out var val) ? val : (short)2048;
                byte[] payload = new byte[3];
                payload[0] = sid;
                BinaryPrimitives.WriteInt16LittleEndian(payload.AsSpan(1, 2), pos);
                res.Add(new Frame(FrameType.RespOk, id, payload, seq));
            }
            else if (id == CanId.ServoTorque)
            {
                res.Add(new Frame(FrameType.RespOk, id, p, seq));
            }
            else if (id == CanId.ServoGetFb)
            {
                byte sid = p.Length > 0 ? p[0] : (byte)1;
                short pos = _mockServoPos.TryGetValue(sid, out var val) ? val : (short)2048;

                // Frame 1: Dynamics (0x410)
                byte[] pDyn = new byte[8];
                pDyn[0] = sid;
                BinaryPrimitives.WriteInt16LittleEndian(pDyn.AsSpan(1, 2), pos);
                BinaryPrimitives.WriteInt16LittleEndian(pDyn.AsSpan(3, 2), 0);
                BinaryPrimitives.WriteInt16LittleEndian(pDyn.AsSpan(5, 2), 50);
                pDyn[7] = 0;
                res.Add(new Frame(FrameType.RespOk, CanId.ServoFbDynamics, pDyn, seq));

                // Frame 2: Health (0x411)
                byte[] pHlt = new byte[8];
                pHlt[0] = sid;
                pHlt[1] = 120; // 12.0V
                pHlt[2] = 35;  // 35C
                pHlt[3] = 0;   // Status OK
                BinaryPrimitives.WriteInt16LittleEndian(pHlt.AsSpan(4, 2), 150); // 150mA
                res.Add(new Frame(FrameType.RespOk, CanId.ServoFbHealth, pHlt, seq));
            }
            else if (id == CanId.ServoFbDynamics)
            {
                byte sid = p.Length > 0 ? p[0] : (byte)1;
                short pos = _mockServoPos.TryGetValue(sid, out var val) ? val : (short)2048;
                byte[] payload = new byte[8];
                payload[0] = sid;
                BinaryPrimitives.WriteInt16LittleEndian(payload.AsSpan(1, 2), pos);
                BinaryPrimitives.WriteInt16LittleEndian(payload.AsSpan(3, 2), 0);
                BinaryPrimitives.WriteInt16LittleEndian(payload.AsSpan(5, 2), 50);
                payload[7] = 0;
                res.Add(new Frame(FrameType.RespOk, id, payload, seq));
            }
            else if (id == CanId.ServoFbHealth)
            {
                byte sid = p.Length > 0 ? p[0] : (byte)1;
                byte[] payload = new byte[8];
                payload[0] = sid;
                payload[1] = 120; // 12.0V
                payload[2] = 35;  // 35C
                payload[3] = 0;   // Status OK
                BinaryPrimitives.WriteInt16LittleEndian(payload.AsSpan(4, 2), 150); // 150mA
                res.Add(new Frame(FrameType.RespOk, id, payload, seq));
            }
            else if (id == CanId.SensorAdcCh0_3 || id == CanId.SensorAdcCh4Meta || id == CanId.SensorAdcAll)
            {
                ushort[] ch = BuildMockAdcChannels();
                _mockAdcSeq++;
                if (_mockAdcRxOk < ushort.MaxValue) _mockAdcRxOk++;
                _mockAdcTotal++;

                byte[] payload = new byte[8];
                if (id == CanId.SensorAdcCh0_3)
                {
                    for (int i = 0; i < 4; i++) WriteUInt16(payload, i * 2, ch[i]);
                }
                else if (id == CanId.SensorAdcCh4Meta)
                {
                    WriteUInt16(payload, 0, ch[4]);
                    payload[2] = _mockAdcSeq;
                    payload[3] = _mockAdcStatus;
                    WriteUInt16(payload, 4, _mockAdcRxOk);
                    WriteUInt16(payload, 6, _mockAdcCrcErr);
                }
                else
                {
                    ulong packed = 0;
                    for (int i = 0; i < 5; i++)
                    {
                        packed |= (ulong)(ch[i] & 0xFFF) << (12 * i);
                    }
                    packed |= (ulong)(_mockAdcStatus & 0x0F) << 60;
                    BinaryPrimitives.WriteUInt64LittleEndian(payload, packed);
                }
                res.Add(new Frame(FrameType.RespOk, id, payload, seq));
            }
            else if (id == CanId.SensorSpiCtrl)
            {
                if (p.Length >= 4)
                {
                    _mockAdcEnabled = p[0];
                    _mockAdcBus = p[1];
                    _mockAdcCs = p[2];
                    _mockAdcPeriod = p[3];
                }
                byte[] payload = new byte[8];
                payload[0] = _mockAdcEnabled;
                payload[1] = _mockAdcBus;
                payload[2] = _mockAdcCs;
                payload[3] = _mockAdcPeriod;
                BinaryPrimitives.WriteUInt32LittleEndian(payload.AsSpan(4, 4), _mockAdcTotal);
                res.Add(new Frame(FrameType.RespOk, id, payload, seq));
            }
            else
            {
                res.Add(new Frame(FrameType.RespOk, id, p, seq));
            }

            return res;
        }

        // --- High Level API ---
        public uint Ping(uint token = 0)
        {
            var resp = Transact(new Frame(FrameType.Req, CanId.SysPing, Encoders.SysPing(token)));
            return Decoders.SysPing(resp.Payload);
        }

        public SysInfo GetInfo()
        {
            var resp = Transact(new Frame(FrameType.Req, CanId.SysInfo));
            return Decoders.SysInfo(resp.Payload);
        }

        public SysUid GetUid()
        {
            var resp1 = Transact(new Frame(FrameType.Req, CanId.SysUidPart1));
            var (uid0, uid1) = Decoders.SysUidPart1(resp1.Payload);
            var resp2 = Transact(new Frame(FrameType.Req, CanId.SysUidPart2));
            var uid2 = Decoders.SysUidPart2(resp2.Payload);
            return new SysUid(uid0, uid1, uid2);
        }

        public uint GetUptime()
        {
            var resp = Transact(new Frame(FrameType.Req, CanId.SysUptime));
            return Decoders.SysUptime(resp.Payload);
        }

        public StepperConfig StepGetConfig()
        {
            var resp = Transact(new Frame(FrameType.Req, CanId.StepGetInfo));
            return Decoders.StepGetInfo(resp.Payload);
        }

        public StepperStatus StepGetStatus()
        {
            var resp = Transact(new Frame(FrameType.Req, CanId.StepGetStatus));
            return Decoders.StepGetStatus(resp.Payload);
        }

        public bool StepEnable(bool enable)
        {
            var resp = Transact(new Frame(FrameType.Req, CanId.StepEnable, Encoders.StepEnable(enable)));
            return Decoders.StepEnable(resp.Payload);
        }

        public (double x, double y) StepGetPosXY()
        {
            var resp = Transact(new Frame(FrameType.Req, CanId.StepGetPosXY));
            return Decoders.StepPosXY(resp.Payload);
        }

        public double StepGetPosZ()
        {
            var resp = Transact(new Frame(FrameType.Req, CanId.StepGetPosZ));
            return Decoders.StepPosZ(resp.Payload);
        }

        public void StepSetSpeed(ushort defaultFeedMmS, ushort defaultAccelMmS2)
        {
            Transact(new Frame(FrameType.Req, CanId.StepSetSpeed,
                Encoders.StepSetSpeed(defaultFeedMmS, defaultAccelMmS2)));
        }

        public void StepMoveXY(double xMm, double yMm)
        {
            Transact(new Frame(FrameType.Req, CanId.StepMoveXY,
                Encoders.StepMoveXY(xMm, yMm)));
        }

        public void StepMoveZ(double zMm, ushort feedMmS, ushort accelMmS2)
        {
            Transact(new Frame(FrameType.Req, CanId.StepMoveZ,
                Encoders.StepMoveZ(zMm, feedMmS, accelMmS2)));
        }

        public void StepJogXY(double vxMmS, double vyMmS, double accelMmS2 = 300.0)
        {
            Transact(new Frame(FrameType.Req, CanId.StepJogXY,
                Encoders.StepJogXY((short)vxMmS, (short)vyMmS, (ushort)accelMmS2)));
        }

        public void StepJogZ(double vzMmS, double accelMmS2 = 300.0)
        {
            Transact(new Frame(FrameType.Req, CanId.StepJogZ,
                Encoders.StepJogZ((short)vzMmS, (ushort)accelMmS2)));
        }

        public void StepStop()
        {
            Transact(new Frame(FrameType.Req, CanId.StepStop));
        }

        public void StepAbort()
        {
            Transact(new Frame(FrameType.Req, CanId.StepAbort));
        }

        public bool ServoPing(byte sid, double timeout = 0.5)
        {
            try
            {
                var resp = Transact(new Frame(FrameType.Req, CanId.ServoPing, Encoders.ServoPing(sid)), timeout);
                return resp.Type == FrameType.RespOk;
            }
            catch
            {
                return false;
            }
        }

        public void ServoSetPos(byte sid, int pos, int speed = 0, int accel = 0)
        {
            Transact(new Frame(FrameType.Req, CanId.ServoSetPos,
                Encoders.ServoSetPos(sid, (short)pos, (short)speed, (byte)accel)));
        }

        public void ServoTorqueEnable(byte sid, bool enable)
        {
            Transact(new Frame(FrameType.Req, CanId.ServoTorque,
                Encoders.ServoTorque(sid, enable ? ServoTorque.On : ServoTorque.Off)));
        }

        public ServoFeedback ServoGetFeedback(byte sid, double? timeoutSec = null)
        {
            var req = new Frame(FrameType.Req, CanId.ServoGetFb, Encoders.ServoGetFb(sid));
            var (fDyn, fHlt) = TransactDual(req, timeoutSec);
            var dyn = Decoders.ServoFbDynamics(fDyn.Payload);
            var hlth = Decoders.ServoFbHealth(fHlt.Payload);
            return new ServoFeedback(dyn, hlth);
        }

        public HapticPingInfo HapticPing(byte token = 0)
        {
            var resp = Transact(new Frame(FrameType.Req, CanId.HapticPing, Encoders.HapticPing(token)));
            return Decoders.HapticPing(resp.Payload);
        }

        public HapticUartDiag HapticUartDiag()
        {
            var resp = Transact(new Frame(FrameType.Req, CanId.HapticDiag));
            return Decoders.HapticUartDiag(resp.Payload);
        }

        public HapticMappingConfig HapticSetConfig(double vMinV, double vMaxV, double fThreshN, double fRatedN, bool saveEeprom)
        {
            byte[] req = Encoders.HapticSetCfg(vMinV, vMaxV, fThreshN, fRatedN, saveEeprom);
            var resp = Transact(new Frame(FrameType.Req, CanId.HapticSetCfg, req), timeoutSec: 1.0);
            return Decoders.HapticMapping(resp.Payload);
        }

        public HapticMappingConfig HapticGetConfig()
        {
            var resp = Transact(new Frame(FrameType.Req, CanId.HapticGetCfg, Encoders.HapticGetCfg()), timeoutSec: 1.0);
            return Decoders.HapticMapping(resp.Payload);
        }

        private byte[] BuildMockMappingPayload()
        {
            ushort packed0 = (ushort)((_mockMapVMinMv & 0x7FFF) | (_mockMapSavedEeprom ? 0x8000 : 0));
            byte[] p = new byte[8];
            BinaryPrimitives.WriteUInt16LittleEndian(p.AsSpan(0, 2), packed0);
            BinaryPrimitives.WriteUInt16LittleEndian(p.AsSpan(2, 2), _mockMapVMaxMv);
            BinaryPrimitives.WriteUInt16LittleEndian(p.AsSpan(4, 2), _mockMapFThreshCn);
            BinaryPrimitives.WriteUInt16LittleEndian(p.AsSpan(6, 2), _mockMapFRatedCn);
            return p;
        }

        public (ushort[] Channels, byte Status) ReadSpiAdcChannels(int? csIdx = null, double? timeoutSec = null)
        {
            var respAll = Transact(
                new Frame(FrameType.Req, CanId.SensorAdcAll, Encoders.SensorAdcReq(csIdx)),
                timeoutSec);
            return Decoders.SensorAdcAll(respAll.Payload);
        }

        public SpiAdcFeedback ReadSpiAdc(int? csIdx = null, double? timeoutSec = null)
        {
            var respAll = Transact(
                new Frame(FrameType.Req, CanId.SensorAdcAll, Encoders.SensorAdcReq(csIdx)),
                timeoutSec);
            var (channels, status) = Decoders.SensorAdcAll(respAll.Payload);

            var respMeta = Transact(
                new Frame(FrameType.Req, CanId.SensorAdcCh4Meta, Encoders.SensorAdcReq(csIdx)),
                timeoutSec);
            var (_, seq, _, rxOk, crcErr) = Decoders.SensorAdcCh4Meta(respMeta.Payload);

            return new SpiAdcFeedback(channels, seq, status, rxOk, crcErr);
        }

        public SpiAdcCtrlStatus ConfigureSpiAdc(bool enable = true, byte busId = 1, byte csIdx = 0,
            byte periodMs = 10, double? timeoutSec = null)
        {
            var resp = Transact(
                new Frame(FrameType.Req, CanId.SensorSpiCtrl,
                    Encoders.SensorSpiCtrl(enable, busId, csIdx, periodMs)),
                timeoutSec);
            return Decoders.SensorSpiCtrl(resp.Payload);
        }

        public SpiAdcCtrlStatus GetSpiAdcStatus(double? timeoutSec = null)
        {
            var resp = Transact(
                new Frame(FrameType.Req, CanId.SensorSpiCtrl, Array.Empty<byte>()),
                timeoutSec);
            return Decoders.SensorSpiCtrl(resp.Payload);
        }

        public void Dispose()
        {
            Disconnect();
        }
    }
}
