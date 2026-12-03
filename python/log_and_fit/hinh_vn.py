"""Định dạng hình cho báo cáo tiếng Việt: dấu phẩy thập phân trên trục và trong mọi chữ của hình.

Dùng:  from hinh_vn import vn_fig;  vn_fig(fig)  ngay trước fig.savefig(...)
"""
import re

from matplotlib.ticker import FuncFormatter

_SO = re.compile(r"(?<=\d)\.(?=\d)")
_TRU = re.compile(r"(?<![^\W\d_])(?<!\d)-(?=\s|\d)")  # dấu trừ trong phương trình: " - 13", "= -0,02" (không đụng PET-CF, 15-70)


def _fmt(v, _pos=None):
    s = f"{v:.6g}"
    if s in ("-0", "-0.0"):
        s = "0"
    return s.replace("-", "−").replace(".", ",")


def vn_fig(fig):
    """Đổi dấu chấm thập phân thành dấu phẩy: nhãn trục số (trừ trục log), chú giải, chữ ghi chú, tiêu đề."""
    for ax in fig.axes:
        for axis in (ax.xaxis, ax.yaxis) + ((ax.zaxis,) if hasattr(ax, "zaxis") else ()):
            if axis.get_scale() == "linear":
                axis.set_major_formatter(FuncFormatter(_fmt))
    fig.canvas.draw()                                   # tạo xong mọi đối tượng chữ rồi mới sửa
    for t in fig.findobj(lambda o: hasattr(o, "get_text") and hasattr(o, "set_text")):
        s = t.get_text()
        if s and not s.startswith("$") and (_SO.search(s) or _TRU.search(s)):
            t.set_text(_TRU.sub("\u2212", _SO.sub(",", s)))
    return fig


def font_times():
    """Chọn font kiểu Times có đủ dấu tiếng Việt cho matplotlib; trả về tên family.

    Ưu tiên Times New Roman; nếu không có (Jetson) thì dùng Liberation Serif bản 2 (cùng kích thước chữ với Times).
    Liberation bản 1 thiếu các chữ ư, ơ, ể, ợ... nên bị loại khỏi danh sách font của matplotlib.
    """
    import glob
    from matplotlib import font_manager as fm
    from matplotlib.ft2font import FT2Font
    names = {f.name for f in fm.fontManager.ttflist}
    if "Times New Roman" in names:
        return "Times New Roman"
    v2 = sorted(glob.glob("/usr/share/fonts/truetype/liberation2/LiberationSerif-*.ttf"))
    if not v2:
        return "DejaVu Sans"
    fm.fontManager.ttflist = [f for f in fm.fontManager.ttflist if f.name != "Liberation Serif"]
    for p in v2:
        fm.fontManager.ttflist.append(fm.ttfFontProperty(FT2Font(p)))
    return "Liberation Serif"
