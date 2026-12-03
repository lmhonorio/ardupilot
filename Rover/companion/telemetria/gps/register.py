"""Substitui somente a fábrica global_position no catálogo desta imagem."""
import xml.etree.ElementTree as ET
from pathlib import Path

path = Path('/opt/ros/jazzy/share/mavros/mavros_plugins.xml')
stock = ET.parse(path).getroot()
plugin = stock.find("class[@name='global_position']")
stock.remove(plugin)
plugin.set('type', plugin.get('type').replace('::GlobalPositionPlugin', '::RoverGlobalPositionPlugin'))
catalog = ET.Element('class_libraries')
catalog.append(stock)
ET.SubElement(catalog, 'library', path='rover_global_position').append(plugin)
ET.ElementTree(catalog).write(path, encoding='utf-8', xml_declaration=True)
