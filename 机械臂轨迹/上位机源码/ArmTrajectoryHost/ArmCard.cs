using System;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Windows.Forms;

namespace ArmTrajectory
{
    /// <summary>单条臂的卡片：记录开关 + 5 个关节的实时角度 + 曲线显示勾选。</summary>
    public sealed class ArmCard : Panel
    {
        public readonly int ArmIndex;
        public readonly Color Accent;
        public readonly ToggleSwitch Toggle;
        public readonly bool[] JointVisible = new bool[5];

        private readonly Label[] _values = new Label[5];
        private readonly CurveBox[] _checks = new CurveBox[5];
        private readonly Label _status;
        private string _statusText = string.Empty;

        public event EventHandler Toggled;
        public event EventHandler JointVisibilityChanged;

        private bool _silent;

        public ArmCard(int armIndex, string caption)
        {
            ArmIndex = armIndex;
            Accent = armIndex == 0 ? Theme.Accent : Theme.Warn;
            Size = new Size(300, 244);
            BackColor = Theme.Panel;
            DoubleBuffered = true;
            SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint |
                     ControlStyles.OptimizedDoubleBuffer | ControlStyles.ResizeRedraw, true);

            Label title = new Label();
            title.Text = caption;
            title.Font = Theme.UIBold;
            title.ForeColor = Accent;
            title.BackColor = Theme.Card;
            title.SetBounds(18, 12, 190, 24);
            Controls.Add(title);

            Toggle = new ToggleSwitch();
            Toggle.SetBounds(226, 10, 58, 30);
            Toggle.OnColor = Accent;
            Toggle.CheckedChanged += delegate { if (!_silent) OnToggled(); };
            Controls.Add(Toggle);

            _status = new Label();
            _status.Text = "未记录";
            _status.Font = Theme.UISmall;
            _status.ForeColor = Theme.Sub;
            _status.BackColor = Theme.Card;
            _status.SetBounds(18, 40, 264, 18);
            Controls.Add(_status);

            for (int joint = 0; joint < 5; joint++)
            {
                int y = 66 + joint * 30;
                Label name = new Label();
                name.Text = Theme.JointNames[joint];
                name.Font = Theme.Ui;
                name.ForeColor = Theme.Sub;
                name.BackColor = Theme.Card;
                name.SetBounds(24, y + 3, 66, 20);
                Controls.Add(name);

                Label value = new Label();
                value.Text = "--";
                value.Font = Theme.Mono;
                value.ForeColor = Theme.Joint(ArmIndex * 5 + joint);
                value.BackColor = Theme.Card;
                value.TextAlign = ContentAlignment.MiddleRight;
                value.SetBounds(92, y + 1, 116, 22);
                Controls.Add(value);
                _values[joint] = value;

                CurveBox check = new CurveBox();
                check.Checked = true;
                check.BackColor = Theme.Card;
                check.Cursor = Cursors.Hand;
                check.SetBounds(216, y + 4, 20, 20);
                int captured = joint;
                check.CheckedChanged += delegate
                {
                    JointVisible[captured] = _checks[captured].Checked;
                    EventHandler handler = JointVisibilityChanged;
                    if (handler != null) handler(this, EventArgs.Empty);
                };
                Controls.Add(check);
                _checks[joint] = check;
                JointVisible[joint] = true;
            }
        }

        private void OnToggled()
        {
            EventHandler handler = Toggled;
            if (handler != null) handler(this, EventArgs.Empty);
        }

        public void SetValues(JointSample sample)
        {
            bool armPresent = sample != null && (sample.Mask & (1 << ArmIndex)) != 0;
            for (int joint = 0; joint < 5; joint++)
            {
                float value = sample == null ? float.NaN : sample.Joints[ArmIndex * 5 + joint];
                if (armPresent && !float.IsNaN(value))
                {
                    _values[joint].Text = value.ToString("0.00") + "\u00B0";
                }
                else
                {
                    _values[joint].Text = "--";
                }
            }
        }

        public void SetStatus(string text)
        {
            if (text == _statusText) return;
            _statusText = text;
            _status.Text = text;
            _status.ForeColor = Toggle.Checked ? Accent : Theme.Sub;
        }

        public void SetSwitchSilently(bool value)
        {
            if (Toggle.Checked == value)
            {
                Toggle.Invalidate();
                return;
            }
            _silent = true;
            try { Toggle.Checked = value; }
            finally { _silent = false; }
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            Graphics g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;
            using (SolidBrush background = new SolidBrush(Theme.Panel))
            {
                g.FillRectangle(background, ClientRectangle);
            }
            Rectangle body = new Rectangle(1, 1, Width - 2, Height - 2);
            using (GraphicsPath path = Rounded(body, 12))
            {
                using (SolidBrush fill = new SolidBrush(Theme.Card)) g.FillPath(fill, path);
                using (Pen border = new Pen(Toggle.Checked ? Accent : Theme.Border, Toggle.Checked ? 1.4f : 1f))
                {
                    g.DrawPath(border, path);
                }
            }
            for (int joint = 0; joint < 5; joint++)
            {
                int y = 66 + joint * 30;
                using (SolidBrush tick = new SolidBrush(Theme.Joint(ArmIndex * 5 + joint)))
                {
                    g.FillRectangle(tick, 15, y + 8, 3, 14);
                }
            }
        }

        private static GraphicsPath Rounded(Rectangle rect, int radius)
        {
            GraphicsPath path = new GraphicsPath();
            int d = radius * 2;
            path.AddArc(rect.Left, rect.Top, d, d, 180, 90);
            path.AddArc(rect.Right - d, rect.Top, d, d, 270, 90);
            path.AddArc(rect.Right - d, rect.Bottom - d, d, d, 0, 90);
            path.AddArc(rect.Left, rect.Bottom - d, d, d, 90, 90);
            path.CloseFigure();
            return path;
        }
    }
}
