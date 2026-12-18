"""checks distances from route points to the walls of the gazebo world"""
import argparse
import math
import xml.etree.ElementTree as ElementTree

WORLD = ('/opt/ardu_ws/install/ardupilot_gz_gazebo/share/ardupilot_gz_gazebo/'
         'worlds/maze.sdf')
ASSIGNED = [(5.2, 1.4), (7.8, 0.2), (8.2, -1.1), (5.8, -0.1), (4.0, 0.8)]
CORRECTED = [(5.2, 1.1), (7.8, 0.2), (8.2, 0.0), (5.8, 0.0), (4.0, 0.8)]


def read_walls(path):
    walls = []
    for link in ElementTree.parse(path).iterfind(".//model[@name='maze']/link"):
        pose = link.find('pose')
        x, y, _, _, _, yaw = map(float, pose.text.split())
        if pose.get('degrees') == 'true':
            yaw = math.radians(yaw)
        shift = float(link.find('collision/pose').text.split()[0])
        length, width, _ = map(
            float, link.find('collision/geometry/box/size').text.split())
        walls.append((x + shift * math.cos(yaw), y + shift * math.sin(yaw),
                      yaw, length, width))
    return walls


def wall_distance(point, wall):
    x, y, yaw, length, width = wall
    dx, dy = point[0] - x, point[1] - y
    along = abs(dx * math.cos(yaw) + dy * math.sin(yaw)) - length / 2
    across = abs(-dx * math.sin(yaw) + dy * math.cos(yaw)) - width / 2
    return math.hypot(max(along, 0.0), max(across, 0.0))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world', default=WORLD)
    parser.add_argument('--clearance', type=float, default=0.8)
    options = parser.parse_args()
    walls = read_walls(options.world)
    for title, points, sign in (('Завдання, x0 + dx', ASSIGNED, 1),
                                ('Завдання, x0 - dx', ASSIGNED, -1),
                                ('Змінений маршрут', CORRECTED, 1)):
        print(title)
        for index, (x, y) in enumerate(points, 1):
            gap = min(wall_distance((sign * x, sign * y), wall) for wall in walls)
            verdict = ('НА СТІНІ' if gap < 1e-6 else
                       'ближче за відступ' if gap < options.clearance - 1e-6 else 'придатна')
            print(f'  P{index} ({sign * x:5.1f}; {sign * y:5.1f})  {gap:.2f} м  {verdict}')


if __name__ == '__main__':
    main()
