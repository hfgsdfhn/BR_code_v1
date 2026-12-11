using System;
using System.Diagnostics;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.IO.Ports;
using System.Threading;
using System.Windows.Forms;

namespace ArmTrajectory
{
    public sealed class MainForm : Form
    {
        private const string DefaultRoot = @"D:\Desktop\ProjectTemplate\2027ROBOCON\First_Project\BR\机械臂轨迹";
        private const string DefaultHint = "波特率默认 921600（与 MCU USART10 一致）· 自动识别 AA55 二进制帧 / $J 文本";

        private readonly string _rootDir;
        private string _logDir;
        private readonly Stopwatch _clock = Stopwatch.StartNew();
        private readonly FrameParser _parser;
        private readonly SampleRing _ring = new SampleRing(32768);

        private Panel _topPanel;
        private Panel _leftPanel;
        private Panel _logPanel;
        private Panel _bottomBar;
        private ChartPanel _chartLeft;
        private ChartPanel _chartRight;
        private ArmCard _leftCard;
        private ArmCard _rightCard;

        private ComboBox _portCombo;
        private ComboBox _baudCombo;
        private ComboBox _windowCombo;
        private Button _connectButton;
        private Button _refreshButton;
        private Button _openDirButton;
        private Button _stopAllButton;
        private Label _spaceHint;
        private Button _clearButton;
        private CheckBox _demoCheck;
        private Label _portStateLabel;
        private Label _hintLabel;
        private Label _dirLabel;
        private Label _leftPathLabel;
        private Label _rightPathLabel;
        private Label _statRate;
        private Label _statFrames;
        private Label _statCrc;
        private Label _statFormat;
        private Label _statLeft;
        private Label _statRight;
        private Label _statClock;

        private SerialLink _link;
        private ArmRecorder _leftRec;
        private ArmRecorder _rightRec;
        private System.Windows.Forms.Timer _uiTimer;
        private System.Windows.Forms.Timer _demoTimer;
        private volatile JointSample _lastSample;
        private long _totalFrames;
        private long _rateFrames;
        private double _rateStart;
        private double _rate;
        private int _demoSeq;

        public MainForm()
        {
            _rootDir = ResolveRoot();
            _logDir = Path.Combine(_rootDir, "轨迹点");
            _parser = new FrameParser(_clock);
            _parser.OnSample = HandleSample;

            Text = "机械臂电机轨迹规划";
            StartPosition = FormStartPosition.CenterScreen;
            ClientSize = new Size(1400, 880);
            MinimumSize = new Size(1180, 760);
            BackColor = Theme.Bg;
            Font = Theme.Ui;
            AutoScaleMode = AutoScaleMode.None;
            DoubleBuffered = true;

            BuildTop();
            BuildLeft();
            BuildChartAndLog();
            BuildBottomBar();

            _uiTimer = new System.Windows.Forms.Timer();
            _uiTimer.Interval = 80;
            _uiTimer.Tick += delegate { OnUiTick(); };
            _uiTimer.Start();

            _demoTimer = new System.Windows.Forms.Timer();
            _demoTimer.Interval = 10;
            _demoTimer.Tick += delegate { OnDemoTick(); };

            _rateStart = _clock.Elapsed.TotalMilliseconds;
            RefreshPorts();
            DoLayout();
        }

        private static string ResolveRoot()
        {
            try
            {
                string marker = Path.Combine(AppContext.BaseDirectory, "轨迹目录.txt");
                if (File.Exists(marker))
                {
                    string custom = File.ReadAllText(marker).Trim();
                    if (custom.Length > 0) return custom;
                }
                if (Directory.Exists(DefaultRoot)) return DefaultRoot;
                Directory.CreateDirectory(DefaultRoot);
            }
            catch (Exception)
            {
            }
            return AppContext.BaseDirectory;
        }

        private void BuildTop()
        {
            _topPanel = new Panel();
            _topPanel.BackColor = Theme.Panel;
            Controls.Add(_topPanel);

            Label title = new Label();
            title.Text = "机械臂电机轨迹规划";
            title.Font = new Font("Microsoft YaHei UI", 17f, FontStyle.Bold);
            title.ForeColor = Theme.Accent;
            title.SetBounds(18, 12, 500, 36);
            _topPanel.Controls.Add(title);

            Label subtitle = new Label();
            subtitle.Text = "左 / 右臂分路记录   ·   实时关节角度   ·   无线 DAPLink 串口";
            subtitle.Font = Theme.UISmall;
            subtitle.ForeColor = Theme.Sub;
            subtitle.SetBounds(20, 52, 520, 20);
            _topPanel.Controls.Add(subtitle);

            AddCaption("串口", 548, 22, 52);
            _portCombo = new ComboBox();
            StyleCombo(_portCombo, true);
            _portCombo.SetBounds(602, 16, 150, 28);
            _topPanel.Controls.Add(_portCombo);

            _refreshButton = Theme.MakeButton("刷新", 56, false);
            _refreshButton.SetBounds(758, 15, 56, 30);
            _refreshButton.Click += delegate { RefreshPorts(); };
            _topPanel.Controls.Add(_refreshButton);

            AddCaption("波特率", 822, 22, 60);
            _baudCombo = new ComboBox();
            StyleCombo(_baudCombo, false);
            _baudCombo.SetBounds(884, 16, 100, 28);
            _baudCombo.Items.AddRange(new object[] { "115200", "230400", "460800", "921600", "1500000", "2000000" });
            _baudCombo.Text = "921600";
            _topPanel.Controls.Add(_baudCombo);

            _connectButton = Theme.MakeButton("连接", 96, true);
            _connectButton.SetBounds(992, 15, 96, 30);
            _connectButton.Click += delegate { OnConnectClick(); };
            _topPanel.Controls.Add(_connectButton);

            _hintLabel = new Label();
            _hintLabel.Text = DefaultHint;
            _hintLabel.Font = Theme.UISmall;
            _hintLabel.ForeColor = Theme.Sub;
            _hintLabel.SetBounds(548, 56, 430, 20);
            _topPanel.Controls.Add(_hintLabel);

            _demoCheck = new CheckBox();
            _demoCheck.Text = "演示模式";
            _demoCheck.Font = Theme.Ui;
            _demoCheck.ForeColor = Theme.Text;
            _demoCheck.BackColor = Theme.Panel;
            _demoCheck.FlatStyle = FlatStyle.Flat;
            _demoCheck.Cursor = Cursors.Hand;
            _demoCheck.SetBounds(982, 54, 104, 24);
            _demoCheck.CheckedChanged += delegate { OnDemoChanged(); };
            _topPanel.Controls.Add(_demoCheck);

            _portStateLabel = new Label();
            _portStateLabel.Text = "未连接";
            _portStateLabel.Font = Theme.Ui;
            _portStateLabel.ForeColor = Theme.Sub;
            _portStateLabel.TextAlign = ContentAlignment.MiddleRight;
            _portStateLabel.SetBounds(1092, 54, 300, 24);
            _topPanel.Controls.Add(_portStateLabel);
        }

        private void AddCaption(string text, int x, int y, int width)
        {
            Label label = new Label();
            label.Text = text;
            label.Font = Theme.Ui;
            label.ForeColor = Theme.Sub;
            label.SetBounds(x, y, width, 20);
            _topPanel.Controls.Add(label);
        }

        private static void StyleCombo(ComboBox combo, bool listOnly)
        {
            combo.BackColor = Theme.Card;
            combo.ForeColor = Theme.Text;
            combo.FlatStyle = FlatStyle.Flat;
            combo.Font = Theme.Ui;
            combo.DropDownStyle = listOnly ? ComboBoxStyle.DropDownList : ComboBoxStyle.DropDown;
        }

        private void BuildLeft()
        {
            _leftPanel = new Panel();
            _leftPanel.BackColor = Theme.Panel;
            Controls.Add(_leftPanel);

            _leftCard = new ArmCard(0, "左臂   L-ARM");
            _leftCard.SetBounds(12, 12, 300, 244);
            _leftCard.Toggled += delegate { OnArmToggled(0); };
            _leftCard.JointVisibilityChanged += delegate { SyncChartVisibility(); };
            _leftPanel.Controls.Add(_leftCard);

            _rightCard = new ArmCard(1, "右臂   R-ARM");
            _rightCard.SetBounds(12, 268, 300, 244);
            _rightCard.Toggled += delegate { OnArmToggled(1); };
            _rightCard.JointVisibilityChanged += delegate { SyncChartVisibility(); };
            _leftPanel.Controls.Add(_rightCard);

            _spaceHint = new Label();
            _spaceHint.AutoSize = false;
            _spaceHint.BackColor = Color.Transparent;
            _spaceHint.ForeColor = Theme.Sub;
            _spaceHint.Font = Theme.UISmall;
            _spaceHint.SetBounds(18, 526, 288, 46);
            _spaceHint.Text = "空格键：开始 / 停止记录\r\n先打开开关，选择要记录的臂";
            _leftPanel.Controls.Add(_spaceHint);

            _leftCard.SetStatus("未选中");
            _rightCard.SetStatus("未选中");
        }

        private void BuildChartAndLog()
        {
            _chartLeft = new ChartPanel();
            _chartLeft.Title = "左臂轨迹 / deg";
            _chartLeft.Bind(_ring);
            for (int i = 5; i < 10; i++) _chartLeft.SeriesVisible[i] = false;
            Controls.Add(_chartLeft);

            _chartRight = new ChartPanel();
            _chartRight.Title = "右臂轨迹 / deg";
            _chartRight.Bind(_ring);
            for (int i = 0; i < 5; i++) _chartRight.SeriesVisible[i] = false;
            Controls.Add(_chartRight);

            _logPanel = new Panel();
            _logPanel.BackColor = Theme.Panel;
            Controls.Add(_logPanel);

            Label caption = new Label();
            caption.Text = "轨迹点输出";
            caption.Font = Theme.UIBold;
            caption.ForeColor = Theme.Text;
            caption.SetBounds(16, 12, 92, 22);
            _logPanel.Controls.Add(caption);

            _dirLabel = new Label();
            _dirLabel.Text = _logDir;
            _dirLabel.Font = Theme.MonoSmall;
            _dirLabel.ForeColor = Theme.Sub;
            _dirLabel.SetBounds(112, 14, 560, 20);
            _logPanel.Controls.Add(_dirLabel);

            _openDirButton = Theme.MakeButton("打开轨迹目录", 118, false);
            _openDirButton.Click += delegate { OpenLogDirectory(); };
            _logPanel.Controls.Add(_openDirButton);

            _stopAllButton = Theme.MakeButton("开始记录  空格", 118, false);
            _stopAllButton.Click += delegate { ToggleRecordAll(); };
            _logPanel.Controls.Add(_stopAllButton);

            _clearButton = Theme.MakeButton("清空曲线", 118, false);
            _clearButton.Click += delegate { _ring.Clear(); InvalidateCharts(); };
            _logPanel.Controls.Add(_clearButton);

            _leftPathLabel = new Label();
            _leftPathLabel.Text = "左臂: 未记录";
            _leftPathLabel.Font = Theme.MonoSmall;
            _leftPathLabel.ForeColor = Theme.Text;
            _leftPathLabel.SetBounds(16, 42, 700, 20);
            _logPanel.Controls.Add(_leftPathLabel);

            _rightPathLabel = new Label();
            _rightPathLabel.Text = "右臂: 未记录";
            _rightPathLabel.Font = Theme.MonoSmall;
            _rightPathLabel.ForeColor = Theme.Text;
            _rightPathLabel.SetBounds(16, 68, 700, 20);
            _logPanel.Controls.Add(_rightPathLabel);

            Label windowCaption = new Label();
            windowCaption.Text = "曲线窗口";
            windowCaption.Font = Theme.Ui;
            windowCaption.ForeColor = Theme.Sub;
            _logPanel.Controls.Add(windowCaption);
            windowCaption.Name = "windowCaption";
            windowCaption.SetBounds(0, 44, 70, 20);

            _windowCombo = new ComboBox();
            StyleCombo(_windowCombo, true);
            _windowCombo.Items.AddRange(new object[] { "10 s", "20 s", "30 s", "60 s" });
            _windowCombo.SelectedIndex = 1;
            _windowCombo.SelectedIndexChanged += delegate
            {
                string text = _windowCombo.Text.Replace(" s", string.Empty);
                double seconds;
                if (double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out seconds) && seconds > 0.5)
                {
                    _chartLeft.WindowSeconds = seconds;
                    _chartRight.WindowSeconds = seconds;
                    InvalidateCharts();
                }
            };
            _logPanel.Controls.Add(_windowCombo);
        }

        private void BuildBottomBar()
        {
            _bottomBar = new Panel();
            _bottomBar.BackColor = Color.FromArgb(19, 24, 31);
            Controls.Add(_bottomBar);

            _statRate = AddStat(16, 150);
            _statFrames = AddStat(170, 150);
            _statCrc = AddStat(320, 150);
            _statFormat = AddStat(470, 150);
            _statLeft = AddStat(620, 170);
            _statRight = AddStat(790, 170);
            _statClock = AddStat(960, 200);
        }

        private Label AddStat(int x, int width)
        {
            Label label = new Label();
            label.Font = Theme.Ui;
            label.ForeColor = Theme.Sub;
            label.Text = "--";
            label.TextAlign = ContentAlignment.MiddleLeft;
            label.SetBounds(x, 0, width, 28);
            _bottomBar.Controls.Add(label);
            return label;
        }

        protected override void OnResize(EventArgs e)
        {
            base.OnResize(e);
            DoLayout();
        }

        private void DoLayout()
        {
            if (_topPanel == null || _bottomBar == null || _leftPanel == null ||
                _chartLeft == null || _chartRight == null || _logPanel == null || _windowCombo == null) return;

            int width = ClientSize.Width;
            int height = ClientSize.Height;
            if (width <= 0 || height <= 0) return;

            _topPanel.SetBounds(0, 0, width, 92);
            _bottomBar.SetBounds(0, height - 28, width, 28);
            _leftPanel.SetBounds(0, 92, 324, height - 92 - 28);

            int logHeight = 108;
            _logPanel.SetBounds(324, height - 28 - logHeight, width - 324, logHeight);
            int chartX = 324 + 12;
            int chartY = 92 + 12;
            int chartW = width - 324 - 24;
            int chartH = height - 92 - 28 - logHeight - 24;
            int upperH = (chartH - 10) / 2;
            _chartLeft.SetBounds(chartX, chartY, chartW, upperH);
            _chartRight.SetBounds(chartX, chartY + upperH + 10, chartW, chartH - upperH - 10);

            int right = _logPanel.Width;
            _stopAllButton.SetBounds(right - 262, 10, 118, 30);
            _openDirButton.SetBounds(right - 136, 10, 118, 30);
            _clearButton.SetBounds(right - 136, 74, 118, 26);

            Control[] windowControls = _logPanel.Controls.Find("windowCaption", false);
            if (windowControls.Length > 0)
            {
                windowControls[0].SetBounds(right - 224, 46, 84, 20);
            }
            _windowCombo.SetBounds(right - 136, 42, 118, 26);
        }

        private void OnArmToggled(int arm)
        {
            ArmCard card = arm == 0 ? _leftCard : _rightCard;
            bool recording = _leftRec != null || _rightRec != null;

            if (!card.Toggle.Checked)
            {
                ArmRecorder recorder = arm == 0 ? _leftRec : _rightRec;
                if (recorder != null)
                {
                    StopRecording(arm);
                }
                else
                {
                    card.SetStatus("未选中");
                }
                UpdateRecordButton();
                return;
            }

            if (recording)
            {
                StartRecording(arm);
            }
            else
            {
                card.SetStatus("已选中 · 按空格开始");
            }
            UpdateRecordButton();
        }

        /* 空格键：开始 / 停止记录当前选中的机械臂 */
        private void ToggleRecordAll()
        {
            if (_leftRec != null || _rightRec != null)
            {
                StopAll();
                UpdateRecordButton();
                return;
            }

            bool left = _leftCard.Toggle.Checked;
            bool right = _rightCard.Toggle.Checked;
            if (!left && !right)
            {
                _leftCard.SetStatus("先打开开关选择本臂");
                _rightCard.SetStatus("先打开开关选择本臂");
                return;
            }

            if (left) StartRecording(0);
            if (right) StartRecording(1);
            UpdateRecordButton();
        }

        private void UpdateRecordButton()
        {
            bool recording = _leftRec != null || _rightRec != null;
            _stopAllButton.Text = recording ? "停止记录  空格" : "开始记录  空格";
        }

        protected override bool ProcessCmdKey(ref Message msg, Keys keyData)
        {
            if (keyData == Keys.Space && !(ActiveControl is ComboBox))
            {
                ToggleRecordAll();
                return true;
            }
            return base.ProcessCmdKey(ref msg, keyData);
        }

        /* ---- 以下钩子仅用于 --selftest，正常界面流程不调用 ---- */

        internal void TestSetLogDir(string dir)
        {
            _logDir = dir;
        }

        internal void TestSelectArm(int arm, bool selected)
        {
            ArmCard card = arm == 0 ? _leftCard : _rightCard;
            card.SetSwitchSilently(selected);
            OnArmToggled(arm);
        }

        internal void TestPressSpace()
        {
            ToggleRecordAll();
        }

        internal void TestFeedSamples(byte[] data)
        {
            _parser.Feed(data, data.Length);
        }

        internal void TestStopAll()
        {
            StopAll();
        }

        internal bool TestIsRecording
        {
            get { return _leftRec != null || _rightRec != null; }
        }

        private string DescribeSource()
        {
            if (_demoCheck.Checked) return "演示模式（上位机内部生成）";
            if (_link != null && _link.IsOpen) return _link.PortName + " @ " + _link.BaudRate + " · 无线 DAPLink 串口";
            return "未连接串口";
        }

        private void StartRecording(int arm)
        {
            ArmCard card = arm == 0 ? _leftCard : _rightCard;
            try
            {
                Directory.CreateDirectory(_logDir);
                string name = arm == 0 ? "左臂" : "右臂";
                ArmRecorder recorder = ArmRecorder.Start(_logDir, name, DescribeSource(), _demoCheck.Checked);
                if (arm == 0) _leftRec = recorder; else _rightRec = recorder;
                string text = name + ": " + Path.GetFileName(recorder.FilePath);
                if (arm == 0) _leftPathLabel.Text = text; else _rightPathLabel.Text = text;
                card.SetStatus("● 记录中   0 点");
            }
            catch (Exception ex)
            {
                MessageBox.Show(this, "创建轨迹文件失败：\n" + ex.Message, Text);
                if (arm == 0) _leftCard.Toggle.Checked = false; else _rightCard.Toggle.Checked = false;
            }
        }

        private void StopRecording(int arm)
        {
            ArmRecorder recorder = arm == 0 ? _leftRec : _rightRec;
            if (recorder == null) return;
            if (arm == 0) _leftRec = null; else _rightRec = null;
            recorder.Stop();
            recorder.Dispose();
            ArmCard card = arm == 0 ? _leftCard : _rightCard;
            card.SetStatus("已保存   " + recorder.Points.ToString("N0") + " 点 · " + recorder.Seconds.ToString("0.0") + " s");
            string text = (arm == 0 ? "左臂: " : "右臂: ") + Path.GetFileName(recorder.FilePath)
                + "   " + recorder.Points.ToString("N0") + " 点 · " + recorder.Seconds.ToString("0.0") + " s";
            if (arm == 0) _leftPathLabel.Text = text; else _rightPathLabel.Text = text;
        }

        private void StopAll()
        {
            if (_leftCard.Toggle.Checked) _leftCard.Toggle.Checked = false;
            if (_rightCard.Toggle.Checked) _rightCard.Toggle.Checked = false;
        }

        private void SyncChartVisibility()
        {
            for (int joint = 0; joint < 5; joint++)
            {
                _chartLeft.SeriesVisible[joint] = _leftCard.JointVisible[joint];
                _chartLeft.SeriesVisible[joint + 5] = false;
                _chartRight.SeriesVisible[joint] = false;
                _chartRight.SeriesVisible[joint + 5] = _rightCard.JointVisible[joint];
            }
            InvalidateCharts();
        }

        private void InvalidateCharts()
        {
            if (_chartLeft != null) _chartLeft.Invalidate();
            if (_chartRight != null) _chartRight.Invalidate();
        }

        private void HandleSample(JointSample sample)
        {
            if (sample == null) return;
            _lastSample = sample;
            Interlocked.Increment(ref _totalFrames);
            Interlocked.Increment(ref _rateFrames);
            _ring.Add(sample);

            ArmRecorder left = _leftRec;
            if (left != null && sample.HasLeft) left.Add(sample, 0);
            ArmRecorder right = _rightRec;
            if (right != null && sample.HasRight) right.Add(sample, 5);
        }

        private void OnSerialData(byte[] data, int count)
        {
            _parser.Feed(data, count);
        }

        private void OnUiTick()
        {
            double now = _clock.Elapsed.TotalMilliseconds;
            if (now - _rateStart >= 1000.0)
            {
                _rate = Interlocked.Read(ref _rateFrames) * 1000.0 / (now - _rateStart);
                Interlocked.Exchange(ref _rateFrames, 0);
                _rateStart = now;
            }

            JointSample sample = _lastSample;
            if (sample != null)
            {
                _leftCard.SetValues(sample);
                _rightCard.SetValues(sample);
            }

            _statRate.Text = "帧率 " + _rate.ToString("0.0") + " Hz";
            _statFrames.Text = "帧数 " + Interlocked.Read(ref _totalFrames).ToString("N0");
            _statCrc.Text = "CRC 错 " + _parser.CrcErrors.ToString("N0");
            _statFormat.Text = "格式错 " + _parser.FormatErrors.ToString("N0");

            ArmRecorder left = _leftRec;
            ArmRecorder right = _rightRec;
            if (left != null)
            {
                _statLeft.Text = "左臂 " + left.Points.ToString("N0") + " 点";
                _leftCard.SetStatus("● 记录中   " + left.Points.ToString("N0") + " 点 · " + left.Seconds.ToString("0.0") + " s");
            }
            else
            {
                _statLeft.Text = "左臂 未记录";
            }
            if (right != null)
            {
                _statRight.Text = "右臂 " + right.Points.ToString("N0") + " 点";
                _rightCard.SetStatus("● 记录中   " + right.Points.ToString("N0") + " 点 · " + right.Seconds.ToString("0.0") + " s");
            }
            else
            {
                _statRight.Text = "右臂 未记录";
            }

            _statClock.Text = "运行 " + TimeSpan.FromMilliseconds(now).ToString(@"hh\:mm\:ss");
            InvalidateCharts();
        }

        private void RefreshPorts()
        {
            string previous = _portCombo.Text;
            string[] ports = SerialPort.GetPortNames();
            Array.Sort(ports, ComparePort);
            _portCombo.BeginUpdate();
            _portCombo.Items.Clear();
            for (int i = 0; i < ports.Length; i++) _portCombo.Items.Add(ports[i]);
            _portCombo.EndUpdate();

            if (ports.Length == 0)
            {
                _portCombo.Text = string.Empty;
                _portStateLabel.Text = "未发现串口";
                _portStateLabel.ForeColor = Theme.Danger;
                return;
            }

            if (previous.Length > 0 && Array.IndexOf(ports, previous) >= 0)
            {
                _portCombo.Text = previous;
            }
            else
            {
                _portCombo.SelectedIndex = ports.Length - 1;
            }
            if (_link == null)
            {
                _portStateLabel.Text = "发现 " + ports.Length + " 个串口";
                _portStateLabel.ForeColor = Theme.Sub;
            }
        }

        private static int ComparePort(string a, string b)
        {
            return PortNumber(a).CompareTo(PortNumber(b));
        }

        private static int PortNumber(string name)
        {
            int value = 0;
            for (int i = 0; i < name.Length; i++)
            {
                char c = name[i];
                if (c >= '0' && c <= '9')
                {
                    value = value * 10 + (c - '0');
                }
            }
            return value;
        }

        private void OnConnectClick()
        {
            if (_link != null)
            {
                DisconnectSerial();
                return;
            }

            if (_demoCheck.Checked) _demoCheck.Checked = false;

            string port = _portCombo.Text.Trim();
            if (port.Length == 0)
            {
                MessageBox.Show(this, "没有可用串口。请确认无线 DAPLink 已插入本机并安装驱动。", Text);
                return;
            }

            int baud;
            if (!int.TryParse(_baudCombo.Text.Trim(), NumberStyles.Integer, CultureInfo.InvariantCulture, out baud) || baud < 1200)
            {
                MessageBox.Show(this, "波特率无效，请填写 1200 以上的整数。", Text);
                return;
            }

            SerialLink link = new SerialLink();
            link.Data += OnSerialData;
            try
            {
                link.Open(port, baud);
                _link = link;
                _portStateLabel.Text = "已连接 " + port + " @ " + baud;
                _portStateLabel.ForeColor = Theme.Ok;
                _connectButton.Text = "断开";
            }
            catch (Exception ex)
            {
                link.Data -= OnSerialData;
                link.Dispose();
                MessageBox.Show(this, "打开串口失败：\n" + ex.Message +
                    "\n\n如果是 DAPLink，请确认该串口未被 Keil、串口助手占用，且波特率与 MCU 一致。", Text);
            }
        }

        private void DisconnectSerial()
        {
            SerialLink link = _link;
            if (link == null) return;
            _link = null;
            try
            {
                link.Data -= OnSerialData;
                link.Dispose();
            }
            catch (Exception)
            {
            }
            _portStateLabel.Text = "未连接";
            _portStateLabel.ForeColor = Theme.Sub;
            _connectButton.Text = "连接";
        }

        private void OnDemoChanged()
        {
            if (_demoCheck.Checked)
            {
                DisconnectSerial();
                _demoTimer.Start();
                _hintLabel.ForeColor = Theme.Warn;
                _hintLabel.Text = "演示模式：角度为上位机模拟值，用于验证界面与日志";
            }
            else
            {
                _demoTimer.Stop();
                _hintLabel.ForeColor = Theme.Sub;
                _hintLabel.Text = DefaultHint;
            }
        }

        private void OnDemoTick()
        {
            double t = _clock.Elapsed.TotalSeconds;
            JointSample sample = new JointSample();
            sample.TMs = t * 1000.0;
            sample.Seq = (uint)(++_demoSeq);
            sample.Mask = 3;
            sample.Joints[0] = (float)(18.0 * Math.Sin(1.10 * t) + 6.0);
            sample.Joints[1] = (float)(34.0 * Math.Sin(0.90 * t + 0.6) - 18.0);
            sample.Joints[2] = (float)(52.0 + 24.0 * Math.Sin(0.70 * t + 1.2));
            sample.Joints[3] = (float)(-26.0 + 14.0 * Math.Sin(1.30 * t));
            sample.Joints[4] = (float)(36.0 * Math.Sin(0.50 * t + 2.0));
            sample.Joints[5] = (float)(-16.0 * Math.Sin(1.00 * t + 0.9) + 10.0);
            sample.Joints[6] = (float)(28.0 * Math.Sin(0.80 * t + 2.2) + 12.0);
            sample.Joints[7] = (float)(-48.0 + 20.0 * Math.Sin(0.60 * t + 0.3));
            sample.Joints[8] = (float)(30.0 + 12.0 * Math.Sin(1.20 * t + 1.7));
            sample.Joints[9] = (float)(-34.0 * Math.Sin(0.55 * t + 0.4));
            HandleSample(sample);
        }

        private void OpenLogDirectory()
        {
            try
            {
                Directory.CreateDirectory(_logDir);
                Process.Start(new ProcessStartInfo { FileName = _logDir, UseShellExecute = true });
            }
            catch (Exception ex)
            {
                MessageBox.Show(this, "打开目录失败：\n" + ex.Message, Text);
            }
        }

        protected override void OnFormClosing(FormClosingEventArgs e)
        {
            try { _uiTimer.Stop(); } catch (Exception) { }
            try { _demoTimer.Stop(); } catch (Exception) { }
            StopRecording(0);
            StopRecording(1);
            UpdateRecordButton();
            DisconnectSerial();
            base.OnFormClosing(e);
        }
    }
}
