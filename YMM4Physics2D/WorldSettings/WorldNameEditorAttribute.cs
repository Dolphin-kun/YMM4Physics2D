using System.Windows;
using YMM4Physics2D.Shared;
using YukkuriMovieMaker.Commons;

namespace YMM4Physics2D.WorldSettings
{
    internal class WorldNameEditorAttribute() : NameEditorAttribute(NameKind.World)
    {
        protected override Action<string>? CreateSettingsHandler(FrameworkElement control, ItemProperty[] itemProperties)
        {
            return WorldSettingsWindow.Open;
        }
    }
}
