#!/usr/bin/env python3
import argparse
import json
from pathlib import Path
from coursework_v15.configuration import load_config
from coursework_v15.world_geometry import read_boxes,validate_route


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--world',type=Path)
    parser.add_argument('--config',type=Path)
    parser.add_argument('--x',type=float,required=True)
    parser.add_argument('--y',type=float,required=True)
    parser.add_argument('--output',type=Path)
    args = parser.parse_args(argv)
    if args.config is None or args.world is None:
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory('coursework_v15'))
        args.config = args.config or share / 'config/variant15.yaml'
        args.world = args.world or share / 'assets/maze.sdf'
    config = load_config(args.config)
    boxes = read_boxes(args.world)
    result = validate_route(boxes,(args.x,args.y),config['offsets_m'],
        config['motion']['takeoff_height_m']+.2,config['map']['clearance_m'],config['map']['control_reserve_m'])
    text = json.dumps(result,ensure_ascii=False,indent=2)
    print(text)
    if args.output:
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(text,encoding='utf-8')
    return 0 if result['valid'] else 2


if __name__=='__main__': raise SystemExit(main())
