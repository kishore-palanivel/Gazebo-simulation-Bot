"""Fail-closed deployment entry point; cannot energize unknown hardware."""
from launch import LaunchDescription
from launch.actions import OpaqueFunction

def disabled(context):
    raise RuntimeError('Hardware deployment disabled. Complete config/hardware.template.yaml, implement and verify the driver adapter, verify sensor safety and obtain explicit motor approval before enabling physical output.')
def generate_launch_description():return LaunchDescription([OpaqueFunction(function=disabled)])
