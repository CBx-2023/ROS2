#!/usr/bin/env python3
"""
YOLO 检测系统启动脚本
一键启动 YOLO 检测器和抓取规划器

用法:
    python3 launch_yolo_system.py [--target TARGET_CLASS] [--auto-grasp]
"""

import subprocess
import sys
import os
import argparse
import signal
import time


def parse_args():
    parser = argparse.ArgumentParser(description='YOLO 检测系统启动器')
    parser.add_argument(
        '--target', '-t',
        type=str,
        default='banana',
        help='目标物体类别 (默认: banana)'
    )
    parser.add_argument(
        '--auto-grasp', '-a',
        action='store_true',
        help='启用自动抓取模式'
    )
    parser.add_argument(
        '--detector-only', '-d',
        action='store_true',
        help='仅启动检测器，不启动抓取规划器'
    )
    parser.add_argument(
        '--confidence', '-c',
        type=float,
        default=0.5,
        help='置信度阈值 (默认: 0.5)'
    )
    parser.add_argument(
        '--model', '-m',
        type=str,
        default='yolov8n.pt',
        help='YOLO 模型路径 (默认: yolov8n.pt)'
    )
    return parser.parse_args()


def main():
    args = parse_args()
    
    # 获取当前脚本目录
    script_dir = os.path.dirname(os.path.abspath(__file__))
    
    processes = []
    
    print("=" * 60)
    print("🚀 YOLO 物体检测系统")
    print("=" * 60)
    print(f"  目标类别: {args.target}")
    print(f"  置信度阈值: {args.confidence}")
    print(f"  自动抓取: {'开启' if args.auto_grasp else '关闭'}")
    print(f"  模型: {args.model}")
    print("=" * 60)
    
    # 启动 YOLO 检测器
    print("\n📷 启动 YOLO 检测器...")
    detector_cmd = [
        sys.executable,
        os.path.join(script_dir, 'yolo_detector.py'),
        '--ros-args',
        '-p', f'target_class:={args.target}',
        '-p', f'confidence_threshold:={args.confidence}',
        '-p', f'model_path:={args.model}'
    ]
    
    detector_proc = subprocess.Popen(detector_cmd)
    processes.append(detector_proc)
    print(f"   PID: {detector_proc.pid}")
    
    # 启动抓取规划器 (可选)
    if not args.detector_only:
        time.sleep(2)  # 等待检测器初始化
        print("\n🤖 启动抓取规划器...")
        planner_cmd = [
            sys.executable,
            os.path.join(script_dir, 'yolo_grasp_planner.py'),
            '--ros-args',
            '-p', f'auto_grasp:={str(args.auto_grasp).lower()}'
        ]
        
        planner_proc = subprocess.Popen(planner_cmd)
        processes.append(planner_proc)
        print(f"   PID: {planner_proc.pid}")
    
    print("\n" + "=" * 60)
    print("✅ 系统已启动!")
    print("\n📝 常用命令:")
    print(f"   切换目标: ros2 param set /yolo_detector target_class <类别>")
    print(f"   手动抓取: ros2 topic pub --once /grasp/trigger std_msgs/msg/Bool '{{data: true}}'")
    print(f"   查看检测: ros2 topic echo /yolo/all_detections")
    print("\n按 Ctrl+C 停止所有进程...")
    print("=" * 60)
    
    # 等待并处理信号
    def signal_handler(sig, frame):
        print("\n\n🛑 正在停止所有进程...")
        for proc in processes:
            proc.terminate()
        for proc in processes:
            proc.wait()
        print("👋 已退出")
        sys.exit(0)
    
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)
    
    # 等待进程
    try:
        for proc in processes:
            proc.wait()
    except KeyboardInterrupt:
        signal_handler(None, None)


if __name__ == '__main__':
    main()
