from argparse import ArgumentParser
from pathlib import Path
import xml.etree.ElementTree as ET


parser = ArgumentParser(description='Generate an isolated MC_02 Keil test project')
parser.add_argument('target', nargs='?', default='fdcan_loopback',
                    choices=('fdcan_loopback', 'board_diagnostics', 'board_validation'))
profile = parser.parse_args().target
board = Path(__file__).resolve().parents[2]
project_dir = board / 'MDK-ARM'
source = project_dir / 'tank_gimbal.uvprojx'
output = project_dir / f'{profile}.uvprojx'

ET.register_namespace('xsi', 'http://www.w3.org/2001/XMLSchema-instance')
tree = ET.parse(source)
[target] = tree.findall('./Targets/Target')
assert target.findtext('TargetName') == 'tank_gimbal'
target.find('TargetName').text = profile
common = target.find('./TargetOption/TargetCommonOption')
common.find('OutputDirectory').text = profile + '\\'
common.find('OutputName').text = profile
common.find('ListingPath').text = profile + '\\'

# Keep this firmware limited to the board, RTOS and HAL generated inputs.
groups = target.find('Groups')
for group in list(groups):
    if group.findtext('GroupName', '').startswith('User/core/'):
        groups.remove(group)
[files] = [items for items in groups.findall('./Group/Files')
           if any(item.findtext('FilePath') == '../Core/Src/freertos.c' for item in items)]
[entry] = [item for item in files if item.findtext('FilePath') == '../Core/Src/freertos.c']
entry_source = 'board_diagnostics' if profile == 'board_validation' else profile
entry.find('FileName').text = f'{entry_source}.c'
entry.find('FilePath').text = f'../tests/{entry_source}/{entry_source}.c'

if profile == 'board_validation':
    loopback = ET.SubElement(files, 'File')
    ET.SubElement(loopback, 'FileName').text = 'fdcan_loopback.c'
    ET.SubElement(loopback, 'FileType').text = entry.findtext('FileType')
    ET.SubElement(loopback, 'FilePath').text = '../tests/fdcan_loopback/fdcan_loopback.c'
    defines = target.find('.//Cads/VariousControls/Define')
    defines.text += ',MC02_BOARD_VALIDATION'

for info in tree.findall('.//targetInfo'):
    if info.get('name') == 'tank_gimbal':
        info.set('name', profile)
with output.open('xb') as stream:
    tree.write(stream, encoding='utf-8', xml_declaration=True)
print(output)
