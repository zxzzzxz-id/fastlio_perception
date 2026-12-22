"""Select one prior for every map consumer before any nodes start."""
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction, SetLaunchConfiguration
from launch.substitutions import LaunchConfiguration
import yaml


def prepare(context):
    source = Path(LaunchConfiguration('map_pcd').perform(context)).expanduser().resolve()
    if not source.is_file() or not source.stat().st_size:
        raise FileNotFoundError(f'找不到有效的实扫地图 {source}')
    config = Path(__file__).resolve().parents[1] / 'config/map.yaml'
    settings = yaml.safe_load(config.read_text(encoding='utf-8'))
    if not isinstance(settings['use_cleaned_map'], bool):
        raise ValueError(f'{config} 中的 use_cleaned_map 须为 true 或 false')
    if not settings['use_cleaned_map']:
        print(f'加载指定地图 {source}', flush=True)
        return [SetLaunchConfiguration('map_pcd', str(source))]

    default_dir = (Path(get_package_share_directory('fast_lio')) / 'PCD/scans.pcd').resolve().parent
    maps = Path(LaunchConfiguration('map_dir', default=str(default_dir)).perform(context))
    target = maps / 'scans_cleaned.pcd'
    if source == target.resolve():
        raise ValueError('清图输入应为原始实扫 PCD，请将 MAP_PCD 指向原图')
    cleaner = Path(get_package_prefix('pcd_map_cleaner')) / 'lib/pcd_map_cleaner/clean_map'
    params = config.parent / settings['cleaner_config']
    prior = maps / settings['prior']
    if prior.resolve() == target.resolve():
        raise ValueError('场地先验与清图输出路径相同')
    args = [cleaner, '--input', source, '--prior', prior, '--config', params]
    if settings['mesh']:
        args.extend(['--mesh', maps / settings['mesh']])
    bag = LaunchConfiguration('cleaner_bag', default='').perform(context)
    if bag:
        args.extend(['--bag', bag])
        mount = LaunchConfiguration('replay_mount', default='').perform(context)
        if mount:
            args.extend(['--mount-config', mount])

    print(f'正在用 pcd_map_cleaner 重新清理 {source}，请等待清图完成', flush=True)
    # Stage on the same filesystem so replacement never exposes a partial PCD.
    with TemporaryDirectory(dir=maps, prefix='.clean-') as tmp:
        stage = Path(tmp)
        subprocess.run([*args, '--output', stage], check=True, stdout=subprocess.DEVNULL)
        report = json.loads((stage / 'report.json').read_text())
        if not (report['registration']['accepted'] and report['pcl_readback_verified']
                and report['retained'] > 0):
            raise RuntimeError('清图配准或 PCD 回读校验失败')
        results = config.parents[1] / 'results/startup'
        results.mkdir(parents=True, exist_ok=True)
        for name in ('report.json', 'alignment.yaml', 'preview.png'):
            (stage / name).replace(results / name)
        (stage / target.name).replace(target)
    print(f"清图完成，保留 {report['retained']} 点，加载 {target}", flush=True)
    return [SetLaunchConfiguration('map_pcd', str(target))]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=prepare)])
