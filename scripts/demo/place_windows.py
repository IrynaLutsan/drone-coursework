"""adds an openbox rule that puts the gazebo window at the left of the screen"""
from pathlib import Path

RULE = ('<application class="Gazebo GUI"><position force="yes"><x>0</x><y>0</y></position>'
        '</application>')

text = Path('/etc/xdg/openbox/rc.xml').read_text(encoding='utf-8')
target = Path.home() / '.config/openbox/rc.xml'
target.parent.mkdir(parents=True, exist_ok=True)
target.write_text(text.replace('</applications>', RULE + '\n</applications>'),
                  encoding='utf-8')
