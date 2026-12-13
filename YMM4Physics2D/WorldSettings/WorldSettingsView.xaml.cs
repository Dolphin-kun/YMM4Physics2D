using System.Windows;
using System.Windows.Controls;

namespace YMM4Physics2D.WorldSettings
{
    public partial class WorldSettingsView : UserControl
    {
        public WorldSettingsView()
        {
            InitializeComponent();
        }

        private void AddWorldButton_Click(object sender, RoutedEventArgs e)
        {
            if (DataContext is not WorldSettingsViewModel viewModel) return;

            var dialog = new WorldNameWindow { Owner = Window.GetWindow(this) };
            if (dialog.ShowDialog() == true) viewModel.AddWorld(dialog.WorldName);
        }

        private void ResetButton_Click(object sender, RoutedEventArgs e)
        {
            if (DataContext is not WorldSettingsViewModel viewModel) return;

            var result = MessageBox.Show(Window.GetWindow(this), Texts.ConfirmResetWorld, Texts.WorldSettings, MessageBoxButton.OKCancel);
            if (result == MessageBoxResult.OK) viewModel.Reset();
        }

        private void WorldComboBox_DropDownOpened(object? sender, EventArgs e)
        {
            (DataContext as WorldSettingsViewModel)?.RefreshWorlds();
        }

        private void CloseButton_Click(object sender, RoutedEventArgs e)
        {
            Window.GetWindow(this)?.Close();
        }
    }
}
