#!/usr/bin/env python3

import json
import os
import sys


def splitWorkspaceJson(inputPath, outputDir):
    with open(inputPath, 'r', encoding='utf-8') as f:
        data = json.load(f)

    frameId = data.get('frame_id', 'base_footprint')
    markerSize = data.get('marker_size', 0.012)
    points = data.get('points', [])

    grouped = {
        'ustten': [],
        'yandan': [],
        'ikisi': [],
        'yok': [],
    }

    for pt in points:
        status = pt.get('status')
        if status in grouped:
            grouped[status].append(pt)

    os.makedirs(outputDir, exist_ok=True)
    fileNames = {
        'ustten': 'workspace_ustten.json',
        'yandan': 'workspace_yandan.json',
        'ikisi': 'workspace_ikisi.json',
        'yok': 'workspace_yok.json',
    }

    for key, fileName in fileNames.items():
        outPath = os.path.join(outputDir, fileName)
        payload = {
            'frame_id': frameId,
            'marker_size': markerSize,
            'points': grouped[key],
        }
        with open(outPath, 'w', encoding='utf-8') as f:
            json.dump(payload, f, indent=2)
        print(f'{outPath}: {len(grouped[key])} nokta')


def main():
    inputPath = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser('~/myc280_ws/workspace_map.json')
    outputDir = sys.argv[2] if len(sys.argv) > 2 else os.path.expanduser('~/myc280_ws')
    splitWorkspaceJson(inputPath, outputDir)


if __name__ == '__main__':
    main()