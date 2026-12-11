import os
import sys
import subprocess

from .resource_helper import resource_path


def lzss_compress(input_data: bytes, skip_padding=False, exact_padding=False) -> bytes:
    if sys.platform == "win32":
        lzss_name = "lzss.exe"
    else:
        lzss_name = "lzss"

    lzss_path = resource_path("lzss/" + lzss_name)
    if not os.path.isfile(lzss_path):
        raise FileNotFoundError(
            "LZSS compressor not found at %s. It is built from lib/lzss/lzss.c and not "
            "shipped with the source; see 'Build the compressor' in docs/cli.md."
            % lzss_path
        )

    lzss_command_line = [lzss_path, "-s"]

    # Don't pad up to the AES blocksize. Used for DSG
    if skip_padding:
        lzss_command_line.append("-p")
    if exact_padding:
        lzss_command_line.append("-e")

    p = subprocess.run(
        lzss_command_line,
        input=input_data,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    if p.returncode != 0:
        raise RuntimeError(
            "LZSS compressor failed (exit code %d): %s"
            % (p.returncode, p.stderr.decode(errors="replace").strip())
        )

    output_data = p.stdout
    return output_data
