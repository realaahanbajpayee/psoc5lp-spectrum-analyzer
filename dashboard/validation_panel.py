"""Qt view and capture controller for reference-based physical validation."""
import csv
from datetime import datetime
from pathlib import Path
import math
import time
from PyQt5.QtCore import QTimer, Qt
from PyQt5.QtGui import QColor
from PyQt5.QtWidgets import (QWidget,QVBoxLayout,QHBoxLayout,QLabel,QPushButton,QComboBox,
    QDoubleSpinBox,QTableWidget,QTableWidgetItem,QHeaderView,QAbstractItemView,QFileDialog,QMessageBox,QGridLayout,QScrollArea,QFrame,QSizePolicy)
from accuracy import (
    Reference, to_peak, filter_gain, compare, summarize,
    AMP_LIMIT, FREQ_LIMIT
)
from peak_analysis import estimate_peaks

class ValidationPanel(QWidget):
    def __init__(self, dashboard):
        super().__init__()
        self.dashboard=dashboard
        self.session=None; self.completed=None; self._preview_key=None; self._preview_time=0.
        layout=QVBoxLayout(self); layout.setContentsMargins(10,10,10,10); layout.setSpacing(7)
        heading=QLabel('Reference accuracy'); heading.setObjectName('SectionTitle'); layout.addWidget(heading)
        intro = QLabel(
            f'Enter known generator values, then capture. '
            f'Limits: ±{AMP_LIMIT:g}% amplitude / ±{FREQ_LIMIT:g} FFT bin.'
        )
        intro.setWordWrap(True)
        layout.addWidget(intro)
        self.context=QLabel('Waiting for live telemetry.'); self.context.setWordWrap(True); self.context.setObjectName('PanelHint'); layout.addWidget(self.context)
        settings=QGridLayout(); settings.setHorizontalSpacing(8); settings.setVerticalSpacing(3)
        self.units=QComboBox(); self.units.addItems(['mV peak','mV pp','V RMS'])
        self.mode=QComboBox(); self.mode.addItems(['Expected spectrum amplitude','Input amplitude + LPF model'])
        self.mode.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon); self.mode.setMinimumContentsLength(22)
        self.mode.setToolTip('Expected spectrum amplitude: enter the reference at the output of the selected signal path. Input + LPF model: calculate the expected filtered amplitude from acknowledged coefficients.')
        self.duration=QDoubleSpinBox(); self.duration.setRange(1,30); self.duration.setDecimals(1); self.duration.setValue(3); self.duration.setSuffix(' s')
        self.threshold=QDoubleSpinBox(); self.threshold.setRange(.1,25); self.threshold.setDecimals(1); self.threshold.setValue(2.5); self.threshold.setSuffix(' %')
        for i,(label,widget) in enumerate([('Amplitude unit',self.units),('Reference basis',self.mode),('Capture duration',self.duration),('Peak threshold',self.threshold)]):
            r,c=divmod(i,2); settings.addWidget(QLabel(label),2*r,c); settings.addWidget(widget,2*r+1,c)
        settings.setColumnStretch(1,2); settings.setColumnStretch(0,1); layout.addLayout(settings)
        self.refs=QTableWidget(0,2); self.refs.setHorizontalHeaderLabels(['Frequency (Hz)','Reference amplitude']); self.refs.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch); self.refs.verticalHeader().hide(); self.refs.verticalHeader().setDefaultSectionSize(28)
        self.refs.setSelectionBehavior(QAbstractItemView.SelectRows); self.refs.setMinimumHeight(86); self.refs.setMaximumHeight(124)
        layout.addWidget(self.refs)
        self.add=QPushButton('+ Tone'); self.remove=QPushButton('Remove'); self.start=QPushButton('Start capture'); self.start.setObjectName('PrimaryButton'); self.cancel=QPushButton('Cancel'); self.cancel.setEnabled(False); self.export=QPushButton('Export CSV'); self.export.setEnabled(False)
        self.add.clicked.connect(self.add_reference); self.remove.clicked.connect(self.remove_reference); self.start.clicked.connect(self.start_capture); self.cancel.clicked.connect(lambda:self.abort('Capture cancelled.')); self.export.clicked.connect(self.export_csv)
        actions=QGridLayout(); actions.setSpacing(5)
        actions.addWidget(self.add,0,0); actions.addWidget(self.remove,0,1); actions.addWidget(self.export,0,2)
        actions.addWidget(self.start,1,0,1,2); actions.addWidget(self.cancel,1,2); layout.addLayout(actions)
        self.result=QLabel('NOT TESTED — enter reference values.'); self.result.setObjectName('ValidationResult'); self.result.setWordWrap(True); layout.addWidget(self.result)
        # Long multi-tone previews scroll internally, not resize the whole instrument.
        self.preview=QLabel('LIVE PREVIEW — enter reference values.'); self.preview.setWordWrap(True); self.preview.setObjectName('DigitalMeter'); self.preview.setAlignment(Qt.AlignTop|Qt.AlignLeft)
        self.preview_scroll=QScrollArea(); self.preview_scroll.setWidgetResizable(True); self.preview_scroll.setFrameShape(QFrame.NoFrame); self.preview_scroll.setMinimumHeight(92); self.preview_scroll.setMaximumHeight(130); self.preview_scroll.setWidget(self.preview); layout.addWidget(self.preview_scroll)
        self.preview.setToolTip('Instantaneous comparison, not a captured result. Frequency error = |measured − reference|/(Fs/128); amplitude error = 100 × (measured − expected)/expected. Capture tests worst observed absolute errors.')
        self.table=QTableWidget(0,4); self.table.setHorizontalHeaderLabels(['Reference','Median','Worst errors','Verdict']); self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch); self.table.verticalHeader().hide(); self.table.verticalHeader().setDefaultSectionSize(76); self.table.setEditTriggers(QAbstractItemView.NoEditTriggers); self.table.setMinimumHeight(125); self.table.setWordWrap(True); layout.addWidget(self.table,1); self.table.hide()
        note=QLabel('Capture checks sampled frames (up to 20 Hz), not every acquired frame. Allow source/filter settling; start with isolated tones ≥4 bins apart.'); note.setWordWrap(True); note.setObjectName('PanelHint'); layout.addWidget(note)
        layout.addStretch(1)
        self.refs.setToolTip('Enter known generator/reference readings, not values copied from the measured trace. Up to 16 tones.')
        self.units.setToolTip('Convert to mV peak: mV pp / 2; V RMS × 1000√2 for sine tones.')
        self.duration.setToolTip('Capture duration in seconds; samples fresh displayed frames at up to 20 Hz. This is not every acquired spectrum.')
        self.threshold.setToolTip('Significant peak threshold = percentage of the strongest independently detected peak. Weak tones below threshold may be missing.')
        self.start.setToolTip('Capture fresh samples and compare worst absolute errors, not just medians. No reference means no result.')
        self.cancel.setToolTip('Stop the current capture without issuing any firmware command.')
        self.export.setToolTip('Export completed capture context, individual measured errors, and summary to CSV.')
        headers=['Known frequency and expected output amplitude (mV peak)','Median estimated frequency and Hann-corrected amplitude (mV peak)','Maximum |Δf|/(Fs/128), limit 1 bin; maximum |100 × (A measured − A expected)/A expected|, limit 10%','PASS only if every sampled measurement meets both limits; REVIEW for estimator limitations. Missing tones / sampled frames.']
        for i,t in enumerate(headers): self.table.horizontalHeaderItem(i).setToolTip(t)
        self.refs.setAlternatingRowColors(True); self.table.setAlternatingRowColors(True)
        self.add_reference(); self.timer=QTimer(self); self.timer.setInterval(100); self.timer.timeout.connect(self.tick); self.timer.start()
    def add_reference(self):
        if self.refs.rowCount()>=16: return
        i=self.refs.rowCount(); self.refs.insertRow(i)
        for j in range(2): self.refs.setItem(i,j,QTableWidgetItem(''))
    def remove_reference(self):
        rows=sorted({i.row() for i in self.refs.selectedIndexes()},reverse=True)
        for row in rows: self.refs.removeRow(row)
        if not self.refs.rowCount(): self.add_reference()
    def _lock(self, state):
        for w in (self.refs,self.units,self.mode,self.duration,self.threshold,self.add,self.remove,self.start): w.setEnabled(not state)
        self.cancel.setEnabled(state); self.export.setEnabled(not state and self.completed is not None)
    def _message(self,text,color='#405a65'):
        self.result.setText(text); self.result.setStyleSheet(f'color:{color};font-weight:700;padding:6px;')
    def _read_references(self,f):
        d=self.dashboard
        bw=f.fs_hz/128; model=self.mode.currentIndex()==1; ack=d._applied_config
        if model and f.lpf_active and (ack is None or ack[:2]!=(f.fs_hz,True)):
            raise ValueError('Apply the LPF configuration and wait for its acknowledgement before using the LPF response model.')
        refs=[]
        for i in range(self.refs.rowCount()):
            values=[self.refs.item(i,j).text().strip() if self.refs.item(i,j) else '' for j in range(2)]
            if not any(values): continue
            freq,amp=map(float,values); amp=to_peak(amp,self.units.currentText())
            if not math.isfinite(freq) or not math.isfinite(amp) or not 0<freq<f.nyquist_hz or amp<=0:
                raise ValueError('Use finite positive amplitude and frequency strictly between DC and Nyquist.')
            expected=amp*filter_gain(freq,f.fs_hz,ack[3]) if model and f.lpf_active else amp
            if expected<=0 or not math.isfinite(expected): raise ValueError('Expected filtered amplitude is not measurable.')
            refs.append(Reference(freq,amp,expected))
        if not refs: raise ValueError('Enter at least one reference tone.')
        freqs=sorted(r.frequency_hz for r in refs)
        if any(b-a<2*bw for a,b in zip(freqs,freqs[1:])): raise ValueError('Reference tones less than two bins apart cannot be independently validated by this estimator.')
        return refs,ack,bw,freqs
    def _update_preview(self,f,fresh):
        d=self.dashboard
        if not self.isVisible() or not fresh or d.display_frozen or d._pending_transaction is not None:
            if self._preview_key is not None: d.set_validation_overlay([]); self._preview_key=None
            self.preview.setText('LIVE PREVIEW — waiting for fresh, unfrozen telemetry.' if self.isVisible() else 'LIVE PREVIEW — open Accuracy to compare.')
            return
        try: refs,_,_,_=self._read_references(f)
        except (ValueError,TypeError) as exc:
            if self._preview_key is not None: d.set_validation_overlay([]); self._preview_key=None
            self.preview.setText('LIVE PREVIEW — '+str(exc)); return
        key=(tuple(refs),d.units_combo.currentText(),f.fs_hz)
        if key!=self._preview_key: d.set_validation_overlay(refs); self._preview_key=key
        # Preview uses same displayed frame as the trace, not a newer queued frame.
        shown=d._displayed_frame
        if shown is None or (shown.fs_hz,shown.lpf_active)!=(f.fs_hz,f.lpf_active):
            d.set_validation_matches([]); self.preview.setText('LIVE PREVIEW — waiting for displayed frame.'); return
        peaks=estimate_peaks(shown.magnitudes_mV,shown.fs_hz,max_peaks=64,significance=self.threshold.value()/100)
        rows=compare(refs,peaks,shown.fs_hz)
        pieces=[]
        for i,row in enumerate(rows):
            if row['measured_hz'] is None: pieces.append(f'R{i+1}: missing'); continue
            pieces.append(f'R{i+1}: {row["measured_hz"]:,.2f} Hz / {row["measured_mV_peak"]:.3f} mV pk | Δf {row["frequency_error_bins"]:.4f} bin | ΔA {row["amplitude_error_percent"]:+.2f}% ({row["status"]})')
        self.preview.setText('LIVE PREVIEW · 5 Hz (not a capture verdict)\n'+'\n'.join(pieces))
        d.set_validation_matches(rows)

    def start_capture(self):
        d=self.dashboard; f=d.latest_frame; now=time.monotonic()
        try:
            if not d.connected or f is None or now-d._last_frame_wall_time>0.5 or d.display_frozen or d._pending_transaction is not None:
                raise ValueError('Connect, resume live display, and wait for fresh telemetry and any configuration ACK.')
            if now-d._last_config_change<2: raise ValueError('Wait at least two seconds after applying configuration; allow longer for low frequency settling.')
            refs,ack,bw,freqs=self._read_references(f)
        except (ValueError,TypeError) as exc:
            self._message(str(exc),'#9b5d0b'); return
        self.completed=None; self.table.setRowCount(0); self.table.hide()
        self.session=dict(refs=refs,fs=f.fs_hz,lpf=f.lpf_active,cutoff=ack[2] if ack and ack[:2]==(f.fs_hz,f.lpf_active) else None,
                          mode=self.mode.currentText(),unit=self.units.currentText(),threshold=self.threshold.value()/100,
                          start=now,duration=self.duration.value(),last=0.,count=0,rows=[],extra=[],extra_frames=0,port=d.connected_port,coefficients=ack[3] if ack and ack[:2]==(f.fs_hz,f.lpf_active) else None,
                          started=datetime.now().astimezone().isoformat(),close_tones=any(b-a<4*bw for a,b in zip(freqs,freqs[1:])))
        self._lock(True); self._message('Capturing fresh spectra…'); self._preview_key=None
    def sample(self, frame, magnitudes, arrival):
        s=self.session
        if not s: return
        now=time.monotonic()
        if (frame.fs_hz,frame.lpf_active)!=(s['fs'],s['lpf']): self.abort('Active device configuration changed.'); return
        if arrival<s['start'] or now-arrival>.5 or now-s['last']<.05 or now-s['start']>s['duration']: return
        peaks=estimate_peaks(magnitudes,frame.fs_hz,max_peaks=64,significance=s['threshold'])
        s['last']=now; s['count']+=1
        rows=compare(s['refs'],peaks,frame.fs_hz)
        for row in rows:
            s['rows'].append(dict(sample=s['count'],elapsed_s=now-s['start'],sequence=frame.sequence,**row))
        used={row['peak_bin'] for row in rows if row['peak_bin'] is not None}
        extra=[p for p in peaks if p['bin'] not in used]
        if extra:
            s['extra_frames']+=1
            s['extra'].extend(dict(sample=s['count'],elapsed_s=now-s['start'],sequence=frame.sequence,**p) for p in extra)
    def tick(self):
        d=self.dashboard; f=d.latest_frame; now=time.monotonic()
        fresh=d.connected and f is not None and now-d._last_frame_wall_time<=.5
        if fresh:
            ack=d._applied_config; fc=ack[2] if ack and ack[:2]==(f.fs_hz,f.lpf_active) else None
            self.context.setText(f'Live: {f.fs_hz:,} Hz · bin {f.fs_hz/128:.3f} Hz · LPF {"ON" if f.lpf_active else "OFF"} · cutoff {str(fc)+" Hz" if fc else "unconfirmed"} · allowed frequency error {FREQ_LIMIT*f.fs_hz/128:.3f} Hz')
        else: self.context.setText('No fresh device telemetry. Connect and resume acquisition.')
        if now-self._preview_time>=.2:
            self._preview_time=now; self._update_preview(f,fresh)
        s=self.session
        if not s: return
        if not fresh or d.display_frozen or d._pending_transaction is not None: self.abort('Capture stopped: telemetry/configuration changed or went stale.'); return
        elapsed=now-s['start']
        if elapsed<s['duration']:
            self._message(f'Capturing {elapsed:.1f}/{s["duration"]:.1f} s · {s["count"]} sampled frames'); return
        if s['count']<max(5,int(s['duration']*5)):
            self.abort('Insufficient fresh samples. Repeat capture with a stable connection.'); return
        self.session=None; self.completed=s; self._lock(False)
        summaries=summarize(s['rows'],len(s['refs'])); s['summary']=summaries
        self.table.setRowCount(len(summaries)); self.table.show()
        def fmt(v): return '—' if v is None else f'{v:.4f}'
        for i,(r,v) in enumerate(zip(s['refs'],summaries)):
            cells=[f'{fmt(r.frequency_hz)} Hz\n{fmt(r.expected_mV_peak)} mV pk',
                   f'{fmt(v["measured_hz"])} Hz\n{fmt(v["measured_mV_peak"])} mV pk',
                   f'{fmt(v["max_freq_error_bins"])} bin\n{fmt(v["max_amp_error_percent"])} %',
                   f'{v["status"]}\nMissing {v["missing"]}/{v["samples"]}']
            for j,t in enumerate(cells):
                item=QTableWidgetItem(t); item.setTextAlignment(Qt.AlignCenter); item.setToolTip(t); self.table.setItem(i,j,item)
                if j==3: item.setForeground(QColor('#24633a' if v['status']=='PASS' else '#a32925' if v['status']=='FAIL' else '#9b5d0b'))
            self.table.resizeRowToContents(i)
        status='FAIL' if any(v['status']=='FAIL' for v in summaries) else 'REVIEW' if s['close_tones'] or s['extra_frames'] or any(v['status']!='PASS' for v in summaries) else 'PASS'
        s['overall']=status
        self._message(f'Last capture: {status} · {s["count"]} sampled frames · {len(s["refs"])} reference tones · {s["fs"]:,} Hz'+(' · close tones: review leakage' if s['close_tones'] else '')+(f' · unlisted peaks in {s["extra_frames"]} samples' if s['extra_frames'] else '')+(' · model-based LPF reference' if s['mode'].startswith('Input') and s['lpf'] else ''),'#24633a' if status=='PASS' else '#a32925' if status=='FAIL' else '#9b5d0b')
    def abort(self,reason):
        if self.session is not None:
            self.session=None; self._lock(False); self._message(reason,'#9b5d0b')
    def export_csv(self):
        s=self.completed
        if s is None: return
        filename,_=QFileDialog.getSaveFileName(self,'Export validation results',str(Path.home()/f'validation_{datetime.now():%Y%m%d_%H%M%S}.csv'),'CSV files (*.csv)')
        if not filename: return
        try:
            with open(filename,'w',newline='',encoding='utf-8') as file:
                w=csv.writer(file); w.writerow(['Reference validation — sampled live spectra'])
                for key in ('started','port','fs','lpf','cutoff','coefficients','mode','unit','threshold','duration','count','extra_frames','overall'): w.writerow([key,s[key]])
                w.writerow(['amplitude_limit_percent', AMP_LIMIT]); w.writerow(['frequency_limit_bins', FREQ_LIMIT]); w.writerow([])
                keys=list(s['summary'][0]); w.writerow(['reference_hz','entered_mV_peak','expected_mV_peak',*keys])
                for r,v in zip(s['refs'],s['summary']): w.writerow([r.frequency_hz,r.input_mV_peak,r.expected_mV_peak,*[v[k] for k in keys]])
                w.writerow([]); keys=list(s['rows'][0]); w.writerow(keys)
                for row in s['rows']: w.writerow([row[k] for k in keys])
                if s['extra']:
                    w.writerow([]); w.writerow(['Unlisted significant peaks']); keys=list(s['extra'][0]); w.writerow(keys)
                    for row in s['extra']: w.writerow([row[k] for k in keys])
        except OSError as exc: QMessageBox.critical(self,'Export failed',str(exc)); return
        self.dashboard._set_status(f'Validation exported: {filename}')
