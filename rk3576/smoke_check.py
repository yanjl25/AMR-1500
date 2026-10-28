"""0.4.1只读接机入口；要求显式build-id，复用唯一版本门禁与记录实现。"""
from pathlib import Path
import runpy

if __name__ == '__main__':
    tool = Path(__file__).resolve().parents[1] / 'tools/amr_debug_monitor.py'
    if not tool.is_file():
        raise SystemExit('交付包缺少配套tools/amr_debug_monitor.py；不要使用历史0.3.0双Action检查。')
    runpy.run_path(str(tool), run_name='__main__')
