# SPDX-License-Identifier: MIT
"""Tests for loading and plotting recordings (plot_imu.py)."""

import matplotlib.pyplot as plt
import pytest

import plot_imu

HEADER = ("rx_us,sample_id,t0_us,capture_us,association_version,"
          "ax_m_s2,ay_m_s2,az_m_s2,gx_rad_s,gy_rad_s,gz_rad_s,saturated\n")


def write(path, rows):
    path.write_text(HEADER + "".join(rows))
    return path


def row(sample_id, t0_us, saturated=0):
    return f"1,{sample_id},{t0_us},{t0_us + 20},1,0.1,-0.2,9.8,0.01,0.02,0.03,{saturated}\n"


def test_load_sorts_by_t0_and_starts_at_zero(tmp_path):
    path = write(tmp_path / "rec.csv", [row(2, 15000), row(1, 10000), row(3, 20000, 1)])
    data = plot_imu.load(path)
    assert data["sample_id"] == [1, 2, 3]
    assert data["t"] == pytest.approx([0.0, 0.005, 0.010])
    assert data["az_m_s2"] == pytest.approx([9.8] * 3)
    assert data["saturated"] == [False, False, True]


def test_load_rejects_empty_recording(tmp_path):
    with pytest.raises(SystemExit):
        plot_imu.load(write(tmp_path / "empty.csv", []))


def test_plot_reports_missing_and_saturated(tmp_path):
    # sample 3 is missing, sample 4 saturated
    data = plot_imu.load(write(tmp_path / "rec.csv",
                               [row(1, 0), row(2, 5000), row(4, 15000, 1)]))
    fig = plot_imu.plot(data, "rec", plt)
    assert "3 samples, 1 missing, 1 saturated" in fig._suptitle.get_text()
    plt.close(fig)
