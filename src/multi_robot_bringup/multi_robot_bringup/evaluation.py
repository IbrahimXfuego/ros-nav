"""Gazebo systems and bridges used only by the Phase 6 recorder."""

from pathlib import Path
import xml.etree.ElementTree as ET


def model_contact_topics(name):
    return [f"/evaluation/{name}/contact_{index}" for index in range(5)]


def instrument_world(world: Path, output: Path):
    document = ET.parse(world)
    ET.SubElement(document.find("world"), "plugin", {
        "filename": "gz-sim-contact-system", "name": "gz::sim::systems::Contact",
    })
    path = output / "instrumented-world.sdf"
    document.write(path, encoding="unicode", xml_declaration=True)
    return path


def decorate_model(sdf, name, evaluate, marker):
    document = ET.fromstring(sdf)
    model = document.find("model")
    if marker:
        visual = ET.SubElement(model.find("link[@name='base_link']"), "visual", {"name": "video_marker"})
        ET.SubElement(visual, "pose").text = "0 0 0.235 0 0 0"
        cylinder = ET.SubElement(ET.SubElement(visual, "geometry"), "cylinder")
        ET.SubElement(cylinder, "radius").text = "0.125"
        ET.SubElement(cylinder, "length").text = "0.012"
        material = ET.SubElement(visual, "material")
        for style in ("ambient", "diffuse", "emissive"):
            ET.SubElement(material, style).text = marker

    if evaluate:
        truth = ET.SubElement(model, "plugin", {
            "filename": "gz-sim-odometry-publisher-system", "name": "gz::sim::systems::OdometryPublisher",
        })
        for key, value in {
            "odom_frame": "world", "robot_base_frame": f"{name}/truth",
            "odom_topic": f"/evaluation/{name}/truth", "odom_publish_frequency": "10", "dimensions": "2",
        }.items():
            ET.SubElement(truth, key).text = value
        collisions = [(link, item) for link in model.findall("link") for item in link.findall("collision")]
        for topic, (link, collision) in zip(model_contact_topics(name), collisions, strict=True):
            sensor = ET.SubElement(link, "sensor", {"name": topic.rsplit("/", 1)[-1], "type": "contact"})
            ET.SubElement(sensor, "topic").text = topic
            ET.SubElement(sensor, "always_on").text = "true"
            ET.SubElement(sensor, "update_rate").text = "20"
            ET.SubElement(ET.SubElement(sensor, "contact"), "collision").text = collision.get("name")
    return ET.tostring(document, encoding="unicode")


def evaluation_bridges(name):
    source_topics = [(f"/evaluation/{name}/truth", "nav_msgs/msg/Odometry", "gz.msgs.Odometry")]
    source_topics.extend(
        (topic, "ros_gz_interfaces/msg/Contacts", "gz.msgs.Contacts") for topic in model_contact_topics(name)
    )
    return {
        topic.rsplit("/", 1)[-1]: {
            "gz_topic_name": topic, "ros_topic_name": topic, "ros_type_name": ros_type,
            "gz_type_name": gz_type, "direction": "GZ_TO_ROS", "qos_profile": "SENSOR_DATA",
        } for topic, ros_type, gz_type in source_topics
    }
