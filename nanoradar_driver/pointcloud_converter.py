from math import atan2, hypot, nan
from struct import Struct
from uuid import uuid5

from radar_msgs.msg import RadarReturn, RadarScan, RadarTrack, RadarTracks
from sensor_msgs.msg import PointCloud2, PointField
from visualization_msgs.msg import Marker, MarkerArray


OBJECT_POINT = Struct("<fffI")


def pointcloud(header, objects):
    fields = [
        PointField(name=name, offset=index * 4, datatype=datatype, count=1)
        for index, (name, datatype) in enumerate((
            ("x", PointField.FLOAT32), ("y", PointField.FLOAT32),
            ("z", PointField.FLOAT32), ("object_id", PointField.UINT32),
        ))
    ]
    return PointCloud2(
        header=header, height=1, width=len(objects), fields=fields, is_bigendian=False,
        point_step=OBJECT_POINT.size, row_step=OBJECT_POINT.size * len(objects), is_dense=True,
        data=b"".join(OBJECT_POINT.pack(obj.x, obj.y, obj.z, obj.object_id) for obj in objects),
    )


def object_scan(header, objects):
    """Represent object centroids in spherical form when explicitly requested."""
    return RadarScan(header=header, returns=[RadarReturn(
        range=hypot(obj.x, obj.y, obj.z),
        azimuth=atan2(obj.y, obj.x),
        elevation=atan2(obj.z, hypot(obj.x, obj.y)),
        doppler_velocity=nan, amplitude=nan,
    ) for obj in objects])


def tracks(header, objects, session_id):
    return RadarTracks(header=header, tracks=[make_track(obj, session_id) for obj in objects])


def make_track(obj, session_id):
    track = RadarTrack()
    track.uuid.uuid = list(uuid5(session_id, str(obj.object_id)).bytes)
    track.position.x, track.position.y, track.position.z = obj.x, obj.y, obj.z
    track.velocity.x = obj.longitudinal_velocity
    track.velocity.y = obj.lateral_velocity
    track.velocity.z = nan
    for vector in (track.acceleration, track.size):
        vector.x = vector.y = vector.z = nan
    for field in ("position_covariance", "velocity_covariance",
                  "acceleration_covariance", "size_covariance"):
        setattr(track, field, [nan] * 6)
    return track


def markers(header, objects, lifetime, namespace="sr75_objects"):
    return MarkerArray(markers=[make_marker(header, obj, lifetime, namespace) for obj in objects])


def make_marker(header, obj, lifetime, namespace):
    marker = Marker(header=header, ns=namespace, id=obj.object_id,
                    type=Marker.SPHERE, action=Marker.ADD, lifetime=lifetime)
    marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = obj.x, obj.y, obj.z
    marker.pose.orientation.w = 1.0
    marker.scale.x = marker.scale.y = marker.scale.z = 0.25
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1.0, 0.55, 0.1, 1.0
    return marker
