using System.Windows;

namespace YMM4Physics2D.WorldSettings
{
    public partial class WorldSettingsWindow : Window
    {
        private static WorldSettingsWindow? openWindow;

        internal WorldSettingsViewModel ViewModel { get; } = new();

        public WorldSettingsWindow()
        {
            InitializeComponent();
            DataContext = ViewModel;
            Activated += (_, _) => ViewModel.RefreshWorlds();
        }

        public static void Open(string world)
        {
            if (openWindow != null)
            {
                openWindow.ViewModel.World = world;
                if (openWindow.WindowState == WindowState.Minimized) openWindow.WindowState = WindowState.Normal;
                openWindow.Activate();
                return;
            }

            openWindow = new WorldSettingsWindow
            {
                Owner = Application.Current.MainWindow
            };
            openWindow.ViewModel.World = world;
            openWindow.ViewModel.RefreshWorlds();
            openWindow.Closed += (_, _) => openWindow = null;
            openWindow.Show();
        }
    }
}
