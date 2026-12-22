# shorter lines of st.py's trace: ... | bash cut.sh [every]
sed 's/ x [^ ]* / /;s/ z [^ ]* / /;s/ w [^ ]* / /;s/drive//;s/\[None, None\]/--/;s/False/F/g;s/True/T/g;s/\[0.0, -*0.0\]//' | cut -c1-240 | awk -v n=${1:-1} 'NR<2 || NR%n==0'
