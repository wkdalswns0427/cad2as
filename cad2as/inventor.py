"""Autodesk Inventor files.

.ipt and .iam are closed formats that only Autodesk software writes.  There are three ways in:

1. A STEP file with the same name next to the Inventor file (exported by hand or by the
   iLogic rule in inventor_tools).
2. On a Windows PC with Inventor installed, this module drives Inventor's own STEP
   translator through COM.
3. Autodesk Fusion opens .ipt/.iam and exports STEP (also on a Mac).

Route 2 needs Inventor and pywin32 and could not be tested on the machine this was
written on.  The translator ID is the one in Autodesk's Inventor API reference.
"""

from __future__ import annotations

import os
import sys
import tempfile

from .cad import CadError

STEP_ADDIN = "{90AF7F40-0C01-11D5-8E83-0010B541CD80}"   # Inventor's "Translator: STEP"
FILE_BROWSE_IO = 13059                                   # IOMechanismEnum.kFileBrowseIOMechanism

HELP = ("Inventor files can only be read by Autodesk software. Do one of these:\n"
        "- Inventor: File > Export > CAD Format > STEP, then open the .stp file here.\n"
        "- Fusion (Mac or Windows): upload the .ipt, or the .iam together with all its parts, open it, "
        "then File > Export > STEP.")


def have_inventor() -> bool:
    if not sys.platform.startswith("win"):
        return False
    try:
        import winreg
        import win32com.client  # noqa: F401
        winreg.CloseKey(winreg.OpenKey(winreg.HKEY_CLASSES_ROOT, "Inventor.Application"))
        return True
    except Exception:
        return False


def status() -> dict:
    return {"inventor": have_inventor(), "platform": sys.platform}


def sibling_step(path: str):
    """A STEP file exported next to the Inventor file, newest first."""
    stem = os.path.splitext(path)[0]
    found = [stem + e for e in (".stp", ".step", ".STP", ".STEP") if os.path.exists(stem + e)]
    return max(found, key=os.path.getmtime) if found else None


def to_step(path: str) -> tuple[str, str]:
    """Return (STEP path, note for the user) for an Inventor file."""
    ext = os.path.splitext(path)[1].lower()
    if ext in (".idw", ".ipj"):
        raise CadError(f"{ext} holds no 3D model. Open the part (.ipt) or assembly (.iam), or its STEP export.")
    sib = sibling_step(path)
    if have_inventor():
        out = os.path.join(tempfile.mkdtemp(prefix="cad2as_"), os.path.splitext(os.path.basename(path))[0] + ".stp")
        export_with_inventor(os.path.abspath(path), out)
        return out, f"Converted {os.path.basename(path)} with Autodesk Inventor."
    if sib:
        stale = os.path.getmtime(sib) + 1 < os.path.getmtime(path)
        if stale:
            raise CadError(f"{os.path.basename(sib)} is older than {os.path.basename(path)}. Export it again so the "
                           "weld paths match the current design.")
        return sib, f"Using {os.path.basename(sib)}, exported from {os.path.basename(path)}."
    if ext not in (".ipt", ".iam"):
        raise CadError(f"{ext} is not an Inventor part or assembly. Parts are .ipt and assemblies are .iam.\n{HELP}")
    raise CadError(HELP)


def export_with_inventor(src: str, dst: str) -> None:
    import pythoncom
    import win32com.client

    pythoncom.CoInitialize()
    app = doc = None
    started = False
    try:
        try:
            app = win32com.client.GetActiveObject("Inventor.Application")
        except Exception:
            app = win32com.client.Dispatch("Inventor.Application")
            app.Visible = False
            started = True
        silent = app.SilentOperation
        app.SilentOperation = True
        try:
            doc = app.Documents.Open(src, False)
            addin = app.ApplicationAddIns.ItemById(STEP_ADDIN)
            if not addin.Activated:
                addin.Activate()
            to = app.TransientObjects
            ctx = to.CreateTranslationContext()
            ctx.Type = FILE_BROWSE_IO
            opts = to.CreateNameValueMap()
            addin.HasSaveCopyAsOptions(doc, ctx, opts)      # fills in Inventor's own defaults (AP214)
            medium = to.CreateDataMedium()
            medium.FileName = dst
            addin.SaveCopyAs(doc, ctx, opts, medium)
        finally:
            if doc is not None:
                doc.Close(True)
            app.SilentOperation = silent
    except CadError:
        raise
    except Exception as e:
        raise CadError(f"Inventor could not export this file ({e}).\n{HELP}")
    finally:
        if started and app is not None:
            try:
                app.Quit()
            except Exception:
                pass
        pythoncom.CoUninitialize()
    if not os.path.exists(dst):
        raise CadError("Inventor finished without writing the STEP file.\n" + HELP)
