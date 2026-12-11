using System;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Windows.Forms;

namespace ArmTrajectory
{
    /// <summary>自绘拨动开关：左臂 / 右臂记录总开关。</summary>
    public sealed class ToggleSwitch : Control
    {
        private bool _checked;

        public Color OnColor = Theme.Ok;
        public Color OffColor = Color.FromArgb(58, 70, 86);

        public event EventHandler CheckedChanged;

        [System.ComponentModel.DefaultValue(false)]
        [System.ComponentModel.DesignerSerializationVisibility(System.ComponentModel.DesignerSerializationVisibility.Hidden)]
        public bool Checked
        {
            get { return _checked; }
            set
            {
                if (_checked == value) return;
                _checked = value;
                Invalidate();
                EventHandler handler = CheckedChanged;
                if (handler != null) handler(this, EventArgs.Empty);
            }
        }

        public ToggleSwitch()
        {
            SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint |
                     ControlStyles.OptimizedDoubleBuffer | ControlStyles.ResizeRedraw |
                     ControlStyles.SupportsTransparentBackColor, true);
            Size = new Size(58, 30);
            Cursor = Cursors.Hand;
            TabStop = false;
        }

        protected override void OnClick(EventArgs e)
        {
            Checked = !Checked;
            base.OnClick(e);
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            Graphics g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;
            Rectangle track = new Rectangle(1, 3, Width - 3, Height - 7);
            int radius = track.Height / 2;
            using (GraphicsPath path = RoundedRect(track, radius))
            using (SolidBrush brush = new SolidBrush(_checked ? OnColor : OffColor))
            {
                g.FillPath(brush, path);
            }
            int knob = track.Height - 6;
            int knobX = _checked ? track.Right - knob - 3 : track.Left + 3;
            using (SolidBrush knobBrush = new SolidBrush(Color.FromArgb(248, 250, 252)))
            {
                g.FillEllipse(knobBrush, knobX, track.Top + 3, knob, knob);
            }
        }

        private static GraphicsPath RoundedRect(Rectangle rect, int radius)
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
