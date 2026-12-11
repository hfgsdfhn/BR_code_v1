using System.Drawing;

namespace ArmTrajectory
{
    public static class Theme
    {
        public static readonly Color Bg = Color.FromArgb(15, 19, 25);
        public static readonly Color Panel = Color.FromArgb(23, 29, 38);
        public static readonly Color Card = Color.FromArgb(30, 38, 49);
        public static readonly Color Border = Color.FromArgb(46, 57, 72);
        public static readonly Color Text = Color.FromArgb(228, 234, 242);
        public static readonly Color Sub = Color.FromArgb(140, 154, 173);
        public static readonly Color Accent = Color.FromArgb(56, 189, 248);
        public static readonly Color Ok = Color.FromArgb(52, 211, 153);
        public static readonly Color Warn = Color.FromArgb(251, 146, 60);
        public static readonly Color Danger = Color.FromArgb(248, 113, 113);
        public static readonly Color ChartBg = Color.FromArgb(17, 22, 29);
        public static readonly Color Grid = Color.FromArgb(35, 44, 57);

        public static readonly Font Ui = new Font("Microsoft YaHei UI", 9.5f);
        public static readonly Font UISmall = new Font("Microsoft YaHei UI", 8.5f);
        public static readonly Font UIBold = new Font("Microsoft YaHei UI", 10f, FontStyle.Bold);
        public static readonly Font Title = new Font("Microsoft YaHei UI", 16f, FontStyle.Bold);
        public static readonly Font Mono = new Font("Consolas", 10f);
        public static readonly Font MonoSmall = new Font("Consolas", 8.5f);

        public static readonly Color[] JointColors =
        {
            Color.FromArgb(34, 211, 238),
            Color.FromArgb(167, 139, 250),
            Color.FromArgb(52, 211, 153),
            Color.FromArgb(244, 114, 182),
            Color.FromArgb(250, 204, 21),
            Color.FromArgb(251, 146, 60),
            Color.FromArgb(248, 113, 113),
            Color.FromArgb(96, 165, 250),
            Color.FromArgb(74, 222, 128),
            Color.FromArgb(232, 121, 249)
        };

        public static readonly string[] JointNames =
        {
            "根部", "肩部", "肘部", "腕部", "旋转"
        };

        public static Color Joint(int index)
        {
            return JointColors[index % JointColors.Length];
        }

        public static Button MakeButton(string text, int width, bool primary)
        {
            Button button = new Button();
            button.Text = text;
            button.Width = width;
            button.Height = 30;
            button.FlatStyle = FlatStyle.Flat;
            button.FlatAppearance.BorderSize = 1;
            button.FlatAppearance.BorderColor = primary ? Theme.Accent : Theme.Border;
            button.BackColor = primary ? Color.FromArgb(20, 72, 96) : Theme.Card;
            button.ForeColor = primary ? Color.FromArgb(224, 246, 255) : Theme.Text;
            button.Font = Theme.Ui;
            button.Cursor = Cursors.Hand;
            button.TabStop = false;
            return button;
        }
    }
}
