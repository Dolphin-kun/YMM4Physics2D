using System.Windows;
using System.Windows.Controls;
using System.Windows.Controls.Primitives;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Shapes;
using YMM4Physics2D.Core;
using YukkuriMovieMaker.Commons;
using YukkuriMovieMaker.Controls;

namespace YMM4Physics2D.Shared
{
    internal class NameEditor : UserControl, IPropertyEditorControl
    {
        private const char PathSeparator = '/';

        private readonly Button menuButton;
        private readonly Button settingsButton;
        private Action<string>? settingsHandler;
        private ContextMenu? openMenu;

        public TextEditor TextEditor { get; }

        public Func<Guid?>? SceneIdProvider { get; set; }

        public NameKind Kind { get; set; }

        public bool AllowsGroup { get; set; }

        public Action<string>? SettingsHandler
        {
            get => settingsHandler;
            set
            {
                settingsHandler = value;
                settingsButton.Visibility = value == null ? Visibility.Collapsed : Visibility.Visible;
            }
        }

        public event EventHandler? BeginEdit;
        public event EventHandler? EndEdit;

        public NameEditor()
        {
            TextEditor = new TextEditor
            {
                AcceptsReturn = false,
                MaxHeight = 100,
            };
            TextEditor.BeginEdit += (_, e) => BeginEdit?.Invoke(this, e);
            TextEditor.EndEdit += (_, e) => EndEdit?.Invoke(this, e);

            menuButton = new Button
            {
                Width = 26,
                Height = 26,
                VerticalAlignment = VerticalAlignment.Top,
                ToolTip = Texts.SelectFromUsedNames,
                Content = new Path
                {
                    Data = Geometry.Parse("M0,0 L8,0 L4,5 Z"),
                    HorizontalAlignment = HorizontalAlignment.Center,
                    VerticalAlignment = VerticalAlignment.Center,
                },
            };
            ((Path)menuButton.Content).SetResourceReference(Shape.FillProperty, SystemColors.ControlTextBrushKey);
            menuButton.Click += MenuButton_Click;
            menuButton.PreviewMouseLeftButtonDown += MenuButton_PreviewMouseLeftButtonDown;
            menuButton.PreviewMouseLeftButtonUp += (_, e) => e.Handled = true;

            settingsButton = new Button
            {
                Width = 26,
                Height = 26,
                VerticalAlignment = VerticalAlignment.Top,
                Visibility = Visibility.Collapsed,
                ToolTip = Texts.OpenWorldSettings,
                Content = new TextBlock
                {
                    Text = "\uE713",
                    FontFamily = new FontFamily("Segoe MDL2 Assets"),
                    HorizontalAlignment = HorizontalAlignment.Center,
                    VerticalAlignment = VerticalAlignment.Center,
                },
            };
            settingsButton.Click += (_, e) =>
            {
                e.Handled = true;
                settingsHandler?.Invoke(TextEditor.Text ?? string.Empty);
            };

            var grid = new Grid();
            grid.ColumnDefinitions.Add(new ColumnDefinition { Width = new GridLength(1, GridUnitType.Star) });
            grid.ColumnDefinitions.Add(new ColumnDefinition { Width = GridLength.Auto });
            grid.ColumnDefinitions.Add(new ColumnDefinition { Width = GridLength.Auto });
            Grid.SetColumn(menuButton, 1);
            Grid.SetColumn(settingsButton, 2);
            grid.Children.Add(TextEditor);
            grid.Children.Add(menuButton);
            grid.Children.Add(settingsButton);
            Content = grid;
        }

        private void MenuButton_PreviewMouseLeftButtonDown(object sender, MouseButtonEventArgs e)
        {
            e.Handled = true;
            OpenMenu();
        }

        private void MenuButton_Click(object sender, RoutedEventArgs e)
        {
            e.Handled = true;
            OpenMenu();
        }

        private void OpenMenu()
        {
            if (openMenu is { IsOpen: true })
            {
                openMenu.IsOpen = false;
                return;
            }

            var menu = new ContextMenu
            {
                PlacementTarget = menuButton,
                Placement = PlacementMode.Bottom,
            };

            Guid? sceneId = SceneIdProvider?.Invoke();
            var names = Kind switch
            {
                NameKind.Trigger => PhysicsManager.GetTriggerNames(sceneId),
                NameKind.World => PhysicsManager.GetWorldNames(sceneId),
                _ => PhysicsManager.GetBodyNames(sceneId),
            };
            if (names.Count == 0)
            {
                string empty = Kind switch
                {
                    NameKind.Trigger => Texts.NoTriggerNames,
                    NameKind.World => Texts.NoWorldNames,
                    _ => Texts.NoObjectNames,
                };
                menu.Items.Add(new MenuItem { Header = CreateHeader(empty), IsEnabled = false });
            }

            else
            {
                var root = new NameNode(string.Empty);
                foreach (var name in names) root.Add(name);
                AddItems(menu.Items, root, string.Empty);
            }

            menu.Closed += (_, _) =>
            {
                if (openMenu == menu) openMenu = null;
            };
            openMenu = menu;
            menu.IsOpen = true;
        }

        private void AddItems(ItemCollection items, NameNode node, string prefix)
        {
            bool hasHeader = false;
            if (AllowsGroup && prefix.Length > 0)
            {
                items.Add(CreateSelectItem(string.Format(Texts.StartsWithAll, prefix), prefix));
                hasHeader = true;
            }
            if (node.FullName != null)
            {
                items.Add(CreateSelectItem(node.FullName, node.FullName));
                hasHeader = true;
            }
            if (hasHeader) items.Add(new Separator());

            foreach (var child in node.Children)
            {
                if (child.Children.Count == 0)
                {
                    items.Add(CreateSelectItem(child.Label, child.FullName!));
                    continue;
                }

                var folder = new MenuItem { Header = CreateHeader(child.Label) };
                AddItems(folder.Items, child, prefix + child.Label + PathSeparator);
                items.Add(folder);
            }
        }

        private MenuItem CreateSelectItem(string label, string name)
        {
            var item = new MenuItem
            {
                Header = CreateHeader(label),
                IsChecked = IsSelected(name),
            };
            item.Click += (_, _) => Select(name);
            return item;
        }

        private bool IsSelected(string name)
        {
            string current = TextEditor.Text ?? string.Empty;
            if (!AllowsGroup) return current == name;

            foreach (var token in ParseTokens(current))
            {
                if (token == name) return true;
            }
            return false;
        }

        private static List<string> ParseTokens(string text)
        {
            var list = new List<string>();
            if (string.IsNullOrWhiteSpace(text)) return list;
            foreach (var part in text.Split([',', '、', '\n', '\r'], StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries))
            {
                if (!list.Contains(part, StringComparer.Ordinal)) list.Add(part);
            }
            return list;
        }

        private static TextBlock CreateHeader(string label)
        {
            return new TextBlock { Text = label };
        }

        private void Select(string name)
        {
            string next;
            if (AllowsGroup)
            {
                var tokens = ParseTokens(TextEditor.Text ?? string.Empty);
                int idx = tokens.IndexOf(name);
                if (idx >= 0) tokens.RemoveAt(idx);
                else tokens.Add(name);
                next = string.Join(", ", tokens);
            }
            else
            {
                next = name;
            }

            BeginEdit?.Invoke(this, EventArgs.Empty);
            TextEditor.Text = next;
            TextEditor.GetBindingExpression(TextEditor.TextProperty)?.UpdateSource();
            EndEdit?.Invoke(this, EventArgs.Empty);
        }

        private sealed class NameNode(string label)
        {
            public string Label { get; } = label;

            public string? FullName { get; private set; }

            public List<NameNode> Children { get; } = [];

            public void Add(string name)
            {
                var node = this;
                foreach (var part in name.Split(PathSeparator))
                {
                    node = node.GetChild(part);
                }
                node.FullName = name;
            }

            private NameNode GetChild(string label)
            {
                foreach (var child in Children)
                {
                    if (child.Label == label) return child;
                }

                var node = new NameNode(label);
                Children.Add(node);
                return node;
            }
        }
    }
}
