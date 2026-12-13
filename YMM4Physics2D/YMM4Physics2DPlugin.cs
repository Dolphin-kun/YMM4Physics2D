using YukkuriMovieMaker.Plugin;
using YukkuriMovieMaker.Plugin.Update;

namespace YMM4Physics2D
{
    public class YMM4Physics2DPlugin : IPlugin
    {
        public string Name => Texts.PluginName;

        public PluginDetailsAttribute Details { get; } = new() { AuthorName = "いるかぁぁ" };

        public IPluginUpdater? Updater { get; } = new GitHubReleasesPluginUpdater<YMM4Physics2DPlugin>("Dolphin-kun", "YMM4Physics2D");
    }
}
