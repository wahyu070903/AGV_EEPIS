find . -type f \( \
    -name "frames_*.gv" -o \
    -name "frames_*.pdf" \
\) -delete

echo "Semua file frames_*.gv dan frames_*.pdf berhasil dihapus."
