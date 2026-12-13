using System.Windows;
using System.Windows.Input;

namespace YMM4Physics2D.WorldSettings
{
    public partial class WorldNameWindow : Window
    {
        public string WorldName => NameTextBox.Text.Trim();

        public WorldNameWindow()
        {
            InitializeComponent();
            Loaded += (_, _) => NameTextBox.Focus();
        }

        private void NameTextBox_KeyDown(object sender, KeyEventArgs e)
        {
            if (e.Key != Key.Enter) return;
            e.Handled = true;
            Accept();
        }

        private void AddButton_Click(object sender, RoutedEventArgs e)
        {
            Accept();
        }

        private void Accept()
        {
            if (WorldName.Length == 0) return;
            DialogResult = true;
        }
    }
}
