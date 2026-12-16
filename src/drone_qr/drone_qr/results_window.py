"""Display the saved mission result independently of ROS callbacks."""
import sys
from pathlib import Path
from PyQt5.QtWidgets import QApplication, QLabel, QPushButton, QVBoxLayout, QWidget


def results_window(report):
    window = QWidget()
    window.setWindowTitle('X3 | Mission results')
    window.setStyleSheet("""
        QWidget { background: #102334; color: #ecf4fc; font-size: 15px; }
        QLabel#heading { color: #63e6bb; font-size: 24px; font-weight: bold; }
        QLabel#values { font-family: monospace; padding: 16px; background: #19364b; }
        QPushButton { background: #24638b; padding: 9px; border-radius: 5px; }
    """)
    layout = QVBoxLayout(window)
    layout.setContentsMargins(24, 22, 24, 22)
    layout.setSpacing(16)
    heading = QLabel('3 of 3 QR codes found')
    heading.setObjectName('heading')
    layout.addWidget(heading)
    status, values = report.split('\n', 1)
    layout.addWidget(QLabel(status))
    table = QLabel(values)
    table.setObjectName('values')
    layout.addWidget(table)
    close = QPushButton('Close')
    close.clicked.connect(window.close)
    layout.addWidget(close)
    return window


if __name__ == '__main__':
    app = QApplication(sys.argv)
    window = results_window(Path(sys.argv[1]).read_text())
    window.show()
    sys.exit(app.exec_())
