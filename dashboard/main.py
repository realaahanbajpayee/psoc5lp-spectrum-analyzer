"""Application entry point for the PSoC-5LP spectrum-analyzer dashboard."""

from __future__ import annotations

import sys

from PyQt5.QtWidgets import QApplication
from PyQt5.QtGui import QColor, QPalette
from PyQt5.QtCore import Qt

from dashboard_ui import SpectrumDashboard


def main() -> int:
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    palette=QPalette()
    for role,color in ((QPalette.Window,"#dedbd0"),(QPalette.WindowText,"#23333b"),(QPalette.Base,"#fffdf4"),(QPalette.AlternateBase,"#ebe8dc"),(QPalette.Text,"#23333b"),(QPalette.Button,"#ebe8dc"),(QPalette.ButtonText,"#23333b"),(QPalette.Highlight,"#315b70"),(QPalette.HighlightedText,"#ffffff"),(QPalette.ToolTipBase,"#fffceb"),(QPalette.ToolTipText,"#182c36")):
        palette.setColor(role,QColor(color))
    app.setPalette(palette)
    app.setApplicationName("PSoC-5LP Spectrum Analyzer")
    app.setOrganizationName("Spectrum Analyzer Project")

    window = SpectrumDashboard()
    window.showMaximized()
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
