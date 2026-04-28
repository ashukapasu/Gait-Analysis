"""
report_generator.py
───────────────────
Generates a clinical PDF report for a gait analysis session using ReportLab.

Contents:
    1. Header — patient info and session summary
    2. Gait parameter table (with normal range comparison)
    3. Joint angle graphs (matplotlib → embedded PNG)
    4. Clinical flags (highlighted in red)
    5. Footer with session metadata

Usage:
    from report_generator import generate_report
    path = generate_report(patient_info, params, angle_history, output_dir)
"""

import io
import os
import math
from datetime import datetime

# ReportLab
from reportlab.lib import colors
from reportlab.lib.enums import TA_CENTER, TA_LEFT, TA_RIGHT
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import getSampleStyleSheet, ParagraphStyle
from reportlab.lib.units import cm, mm
from reportlab.platypus import (
    BaseDocTemplate, Frame, Image, NextPageTemplate,
    PageBreak, PageTemplate, Paragraph, Spacer, Table, TableStyle
)

# Matplotlib for angle graphs
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.ticker as ticker
import numpy as np


# ─────────────────────────────────────────────────────────────
#  Color Palette (dark clinical theme)
# ─────────────────────────────────────────────────────────────
C_PRIMARY   = colors.HexColor('#1E90FF')   # Dodger blue
C_ACCENT    = colors.HexColor('#00C896')   # Teal
C_WARN      = colors.HexColor('#FF4444')   # Red (flags)
C_DARK      = colors.HexColor('#1A1A2E')   # Near-black header
C_MID       = colors.HexColor('#16213E')
C_LIGHT_BG  = colors.HexColor('#F4F6FA')
C_TABLE_HDR = colors.HexColor('#2D4A7A')
C_ROW_ALT   = colors.HexColor('#EEF2FA')
C_FLAG_BG   = colors.HexColor('#FFF0F0')
C_NORMAL    = colors.HexColor('#22AA55')

NORMAL_RANGES = {
    'Cadence':              ('100–120', 'steps/min'),
    'Step Time':            ('0.4–0.7', 's'),
    'Stride Time (L)':      ('0.8–1.4', 's'),
    'Stride Time (R)':      ('0.8–1.4', 's'),
    'Stance % (L)':         ('55–65',   '%'),
    'Stance % (R)':         ('55–65',   '%'),
    'Swing % (L)':          ('35–45',   '%'),
    'Swing % (R)':          ('35–45',   '%'),
    'Symmetry Index':       ('< 10',    '%'),
    'Step Count':           ('—',       'steps'),
    'Postural Sway':        ('< 2',     '°'),
    'Peak Hip Flex (L)':    ('25–45',   '°'),
    'Peak Hip Flex (R)':    ('25–45',   '°'),
    'Peak Knee Flex (L)':   ('55–75',   '°'),
    'Peak Knee Flex (R)':   ('55–75',   '°'),
    'Peak Ankle Dorsi (L)': ('8–18',    '°'),
    'Peak Ankle Dorsi (R)': ('8–18',    '°'),
}


# ─────────────────────────────────────────────────────────────
#  Angle Graph Generator
# ─────────────────────────────────────────────────────────────

def _make_angle_graph(angle_history, title, keys, colors_list):
    """Render a matplotlib figure and return it as a BytesIO PNG buffer."""
    times = angle_history.get('times', [])
    if not times:
        return None

    t_sec = [(t - times[0]) / 1000.0 for t in times]

    fig, ax = plt.subplots(figsize=(7, 2.8))
    fig.patch.set_facecolor('#0F1626')
    ax.set_facecolor('#0F1626')

    for key, col in zip(keys, colors_list):
        vals = angle_history.get(key, [])
        if vals:
            ax.plot(t_sec[:len(vals)], vals, color=col, linewidth=1.2, label=key)

    ax.set_title(title, color='white', fontsize=9, pad=4)
    ax.set_xlabel('Time (s)', color='#AAAACC', fontsize=7)
    ax.set_ylabel('Angle (°)', color='#AAAACC', fontsize=7)
    ax.tick_params(colors='#AAAACC', labelsize=7)
    ax.spines[:].set_color('#334466')
    ax.axhline(0, color='#445566', linewidth=0.5, linestyle='--')
    ax.legend(fontsize=7, facecolor='#1A2A4A', labelcolor='white',
              edgecolor='#334466', loc='upper right')
    ax.yaxis.set_major_formatter(ticker.FormatStrFormatter('%d°'))
    ax.grid(True, color='#1E3050', linewidth=0.4)

    plt.tight_layout(pad=0.5)
    buf = io.BytesIO()
    plt.savefig(buf, format='png', dpi=150, bbox_inches='tight',
                facecolor=fig.get_facecolor())
    plt.close(fig)
    buf.seek(0)
    return buf


# ─────────────────────────────────────────────────────────────
#  Main Report Generator
# ─────────────────────────────────────────────────────────────

def generate_report(patient_info: dict, params: dict,
                    angle_history: dict, output_dir: str) -> str:
    """
    Generate a PDF clinical gait report.

    Args:
        patient_info: {'name', 'age', 'id', 'clinician', 'notes'}
        params:       GaitProcessor.params dict
        angle_history: GaitProcessor.get_angle_history() dict
        output_dir:   Directory to save the PDF

    Returns:
        Absolute path to the generated PDF file.
    """
    os.makedirs(output_dir, exist_ok=True)

    ts       = datetime.now()
    ts_str   = ts.strftime('%Y%m%d_%H%M%S')
    name_slug = patient_info.get('name', 'Unknown').replace(' ', '_')
    filename  = f"GaitReport_{name_slug}_{ts_str}.pdf"
    filepath  = os.path.join(output_dir, filename)

    doc = BaseDocTemplate(
        filepath,
        pagesize=A4,
        leftMargin=2*cm, rightMargin=2*cm,
        topMargin=2.5*cm, bottomMargin=2*cm,
    )

    W, H = A4
    frame = Frame(doc.leftMargin, doc.bottomMargin,
                  W - doc.leftMargin - doc.rightMargin,
                  H - doc.topMargin - doc.bottomMargin,
                  id='main')

    def _header_footer(canvas, doc):
        canvas.saveState()
        # Header bar
        canvas.setFillColor(C_DARK)
        canvas.rect(0, H - 1.8*cm, W, 1.8*cm, fill=True, stroke=False)
        canvas.setFillColor(C_PRIMARY)
        canvas.setFont('Helvetica-Bold', 13)
        canvas.drawString(2*cm, H - 1.2*cm, 'GAIT ANALYSIS REPORT')
        canvas.setFillColor(colors.white)
        canvas.setFont('Helvetica', 8)
        canvas.drawRightString(W - 2*cm, H - 1.2*cm,
                               ts.strftime('%d %B %Y  |  %H:%M'))
        # Footer
        canvas.setFillColor(colors.HexColor('#888888'))
        canvas.setFont('Helvetica', 7)
        canvas.drawString(2*cm, 1.2*cm, 'Gait Analysis System  —  Confidential Clinical Record')
        canvas.drawRightString(W - 2*cm, 1.2*cm, f'Page {doc.page}')
        canvas.restoreState()

    doc.addPageTemplates([
        PageTemplate(id='main', frames=[frame], onPage=_header_footer)
    ])

    styles = getSampleStyleSheet()
    story  = []

    def S(name, **kwargs):
        return ParagraphStyle(name, parent=styles['Normal'], **kwargs)

    st_title   = S('title',   fontSize=16, textColor=C_PRIMARY,  spaceAfter=4, fontName='Helvetica-Bold')
    st_section = S('section', fontSize=11, textColor=C_TABLE_HDR, spaceAfter=4, fontName='Helvetica-Bold',
                   spaceBefore=12)
    st_body    = S('body',    fontSize=9,  textColor=colors.HexColor('#222222'), leading=14)
    st_flag    = S('flag',    fontSize=9,  textColor=C_WARN, fontName='Helvetica-Bold', leading=13)
    st_normal  = S('normal',  fontSize=9,  textColor=C_NORMAL, fontName='Helvetica-Bold')

    # ── Patient Info ─────────────────────────────────────────
    story.append(Spacer(1, 0.3*cm))
    story.append(Paragraph('Clinical Gait Analysis Report', st_title))

    info_data = [
        ['Patient Name', patient_info.get('name', '—'),
         'Patient ID',   patient_info.get('id', '—')],
        ['Age',          patient_info.get('age', '—'),
         'Clinician',    patient_info.get('clinician', '—')],
        ['Date',         ts.strftime('%d %B %Y'),
         'Session Time', ts.strftime('%H:%M:%S')],
        ['Duration',     patient_info.get('duration', '—'),
         'Steps',        str(params.get('step_count', 0))],
    ]
    info_table = Table(info_data, colWidths=[3.5*cm, 6*cm, 3.5*cm, 4.5*cm])
    info_table.setStyle(TableStyle([
        ('BACKGROUND', (0,0), (0,-1), C_LIGHT_BG),
        ('BACKGROUND', (2,0), (2,-1), C_LIGHT_BG),
        ('TEXTCOLOR',  (0,0), (0,-1), C_TABLE_HDR),
        ('TEXTCOLOR',  (2,0), (2,-1), C_TABLE_HDR),
        ('FONTNAME',   (0,0), (-1,-1), 'Helvetica'),
        ('FONTNAME',   (0,0), (0,-1), 'Helvetica-Bold'),
        ('FONTNAME',   (2,0), (2,-1), 'Helvetica-Bold'),
        ('FONTSIZE',   (0,0), (-1,-1), 9),
        ('GRID',       (0,0), (-1,-1), 0.5, colors.HexColor('#CCCCCC')),
        ('ROWBACKGROUNDS', (0,0), (-1,-1), [colors.white, C_LIGHT_BG]),
        ('PADDING',    (0,0), (-1,-1), 6),
    ]))
    story.append(info_table)
    if patient_info.get('notes'):
        story.append(Spacer(1, 0.2*cm))
        story.append(Paragraph(f"<b>Clinical Notes:</b> {patient_info['notes']}", st_body))

    # ── Gait Parameter Table ─────────────────────────────────
    story.append(Paragraph('Gait Parameter Summary', st_section))

    param_rows = [
        ['Parameter', 'Value', 'Unit', 'Normal Range', 'Status'],
        ['Cadence',             params.get('cadence', 0),         'steps/min', '100–120', None],
        ['Step Time',           params.get('step_time', 0),        's',         '0.4–0.7', None],
        ['Stride Time (L)',     params.get('stride_time_l', 0),    's',         '0.8–1.4', None],
        ['Stride Time (R)',     params.get('stride_time_r', 0),    's',         '0.8–1.4', None],
        ['Stance % (L)',        params.get('stance_pct_l', 0),     '%',         '55–65',   None],
        ['Stance % (R)',        params.get('stance_pct_r', 0),     '%',         '55–65',   None],
        ['Swing % (L)',         params.get('swing_pct_l', 0),      '%',         '35–45',   None],
        ['Swing % (R)',         params.get('swing_pct_r', 0),      '%',         '35–45',   None],
        ['Symmetry Index',      params.get('symmetry_idx', 0),     '%',         '< 10',    None],
        ['Peak Hip Flex (L)',   params.get('peak_hip_flex_l', 0),  '°',         '25–45',   None],
        ['Peak Hip Flex (R)',   params.get('peak_hip_flex_r', 0),  '°',         '25–45',   None],
        ['Peak Knee Flex (L)',  params.get('peak_knee_flex_l', 0), '°',         '55–75',   None],
        ['Peak Knee Flex (R)',  params.get('peak_knee_flex_r', 0), '°',         '55–75',   None],
        ['Peak Ankle (L)',      params.get('peak_ankle_l', 0),     '°',         '8–18',    None],
        ['Peak Ankle (R)',      params.get('peak_ankle_r', 0),     '°',         '8–18',    None],
        ['Postural Sway',       params.get('postural_sway', 0),    '°',         '< 2',     None],
        ['Step Count',          params.get('step_count', 0),       'steps',     '—',       None],
    ]

    param_rows[0][4] = 'Status'

    rendered_rows = [param_rows[0]]  # header
    flag_row_indices = []

    for idx, row in enumerate(param_rows[1:], 1):
        name, val, unit, norm, _ = row
        val_str = f"{val:.1f}" if isinstance(val, float) else str(val)
        is_flagged = any(name in f for f in params.get('flags', []))
        status = '⚠ Out of range' if is_flagged else '✓ Normal'
        rendered_rows.append([name, val_str, unit, norm, status])
        if is_flagged:
            flag_row_indices.append(idx)

    col_widths = [5.5*cm, 2.5*cm, 2*cm, 3*cm, 4*cm]
    param_table = Table(rendered_rows, colWidths=col_widths)
    ts_style = [
        # Header
        ('BACKGROUND',  (0,0), (-1,0), C_TABLE_HDR),
        ('TEXTCOLOR',   (0,0), (-1,0), colors.white),
        ('FONTNAME',    (0,0), (-1,0), 'Helvetica-Bold'),
        ('FONTSIZE',    (0,0), (-1,-1), 8.5),
        ('PADDING',     (0,0), (-1,-1), 5),
        ('GRID',        (0,0), (-1,-1), 0.4, colors.HexColor('#CCCCCC')),
        ('ALIGN',       (1,0), (-1,-1), 'CENTER'),
        ('ROWBACKGROUNDS', (0,1), (-1,-1), [colors.white, C_LIGHT_BG]),
    ]
    # Highlight flagged rows
    for ri in flag_row_indices:
        ts_style.append(('BACKGROUND', (0,ri), (-1,ri), C_FLAG_BG))
        ts_style.append(('TEXTCOLOR',  (-1,ri), (-1,ri), C_WARN))
        ts_style.append(('FONTNAME',   (-1,ri), (-1,ri), 'Helvetica-Bold'))

    param_table.setStyle(TableStyle(ts_style))
    story.append(param_table)

    # ── Joint Angle Graphs ───────────────────────────────────
    story.append(Paragraph('Joint Angle Profiles', st_section))

    graph_specs = [
        ('Hip Flexion/Extension',
         ['L_Hip', 'R_Hip'],
         ['#4FC3F7', '#FF8A65']),
        ('Knee Flexion/Extension',
         ['L_Knee', 'R_Knee'],
         ['#81C784', '#F06292']),
        ('Ankle Dorsi/Plantarflexion',
         ['L_Ankle', 'R_Ankle'],
         ['#FFD54F', '#CE93D8']),
    ]

    for title, keys, cols in graph_specs:
        buf = _make_angle_graph(angle_history, title, keys, cols)
        if buf:
            img = Image(buf, width=16*cm, height=5.5*cm)
            story.append(img)
            story.append(Spacer(1, 0.3*cm))

    # ── Clinical Flags ────────────────────────────────────────
    flags = params.get('flags', [])
    story.append(Paragraph('Clinical Observations', st_section))

    if not flags:
        story.append(Paragraph('✓  All measured parameters are within normal clinical ranges.', st_normal))
    else:
        story.append(Paragraph(
            f'<b>{len(flags)} parameter(s) outside normal range:</b>', st_body))
        story.append(Spacer(1, 0.2*cm))
        for flag_text in flags:
            story.append(Paragraph(f'⚠  {flag_text}', st_flag))
            story.append(Spacer(1, 0.1*cm))

    story.append(Spacer(1, 0.5*cm))
    story.append(Paragraph(
        '<i>This report is generated automatically by the Gait Analysis System and should '
        'be interpreted by a qualified clinician in conjunction with clinical examination.</i>',
        S('disclaimer', fontSize=7.5, textColor=colors.HexColor('#888888'))
    ))

    doc.build(story)
    print(f"[ReportGenerator] PDF saved: {filepath}")
    return filepath
