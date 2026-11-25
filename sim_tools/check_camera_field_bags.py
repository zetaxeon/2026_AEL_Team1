"""Read SQLite rosbag metadata and verify the matching camera calibration."""

import argparse
from contextlib import closing
from pathlib import Path
import sqlite3

from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image
import yaml


IMAGE_TOPIC = '/flir_camera/image_raw'
INFO_TOPIC = '/flir_camera/camera_info'
CALIBRATION_FIELDS = {
    'camera_matrix': 'k',
    'distortion_coefficients': 'd',
    'rectification_matrix': 'r',
    'projection_matrix': 'p',
}


def topic_summary(connection, name):
    return connection.execute(
        'SELECT count(*), min(messages.timestamp), max(messages.timestamp) '
        'FROM messages JOIN topics ON topics.id = messages.topic_id WHERE topics.name = ?',
        (name,),
    ).fetchone()


def first_message(connection, name, message_type):
    row = connection.execute(
        'SELECT messages.data FROM messages JOIN topics ON topics.id = messages.topic_id '
        'WHERE topics.name = ? ORDER BY messages.timestamp LIMIT 1',
        (name,),
    ).fetchone()
    return deserialize_message(row[0], message_type) if row else None


def report_bag(folder):
    databases = sorted(folder.glob('*.db3'))
    if not databases or not (folder / 'metadata.yaml').is_file():
        raise ValueError('SQLite bag or metadata.yaml missing')

    calibration = yaml.safe_load((folder / 'ost.yaml').read_text())
    resolution = calibration['image_width'], calibration['image_height']
    frame_count = info_count = 0
    starts, ends = [], []
    for database in databases:
        with closing(sqlite3.connect(database.resolve().as_uri() + '?mode=ro', uri=True)) as connection:
            frames, start, end = topic_summary(connection, IMAGE_TOPIC)
            infos, _, _ = topic_summary(connection, INFO_TOPIC)
            frame_count += frames
            info_count += infos
            if frames:
                starts.append(start)
                ends.append(end)
                image = first_message(connection, IMAGE_TOPIC, Image)
                if (image.width, image.height) != resolution:
                    raise ValueError(f'{database.name} image resolution differs from ost.yaml')
            if infos:
                info = first_message(connection, INFO_TOPIC, CameraInfo)
                if (info.width, info.height) != resolution or info.distortion_model != calibration['distortion_model']:
                    raise ValueError(f'{database.name} CameraInfo geometry differs from ost.yaml')
                for key, field in CALIBRATION_FIELDS.items():
                    if list(getattr(info, field)) != calibration[key]['data']:
                        raise ValueError(f'{database.name} CameraInfo {field} differs from ost.yaml')

    if not frame_count or not info_count:
        raise ValueError('image_raw or camera_info not found in the bag')
    duration = (max(ends) - min(starts)) / 1e9
    rate = (frame_count - 1) / duration if duration else 0.0
    width, height = resolution
    print(f'{folder.name}: {frame_count} images, {info_count} CameraInfo, {width}x{height}, '
          f'{duration:.1f}s, {rate:.1f} Hz; CameraInfo matches ost.yaml')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags', nargs='+', type=Path)
    args = parser.parse_args()
    failed = False
    for folder in args.bags:
        try:
            report_bag(folder)
        except (OSError, KeyError, TypeError, ValueError, sqlite3.Error) as error:
            print(f'{folder}: {error}')
            failed = True
    return int(failed)


if __name__ == '__main__':
    raise SystemExit(main())
