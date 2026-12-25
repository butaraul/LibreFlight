#!/bin/zsh
# Downloads the original aircraft and aerodynamics projects, at the exact versions this game was made from, into web/.
set -e; cd "$(dirname "$0")/.."; mkdir -p web/planes
get(){ [[ -d $1 ]] && return; git init -q $1; git -C $1 fetch -q --depth 1 https://github.com/$2.git $3; git -C $1 checkout -q FETCH_HEAD; echo $1; }
get web/planes/f14 Zaretto/f-14b f4ad134c9db0d99426f0bdff07792a57d1d00ccf
get web/planes/f15 Megaf/F-15 a64be5554185789b3ac639e5814cf3bd739dabac
get web/planes/a10 l0k1/A-10 a038d99c7d725e9915e59072c62d01b3d542dbcd
get web/planes/mig29 Mercenary-Mercury/MiG-29_9-12 d4a299bf88412f579b2067874989a8088b2f6d66
get web/planes/b737 soitanen/737-800 5faef486500aba227804b59b014faf9619e3a18d
get web/planes/b747 Gijsrooy/747-400 fce72d24adb6dd47075cc9dfa40f8bed6ea00e0e
get web/planes/a380 LincolnWorks-FlightGear/A380-omega fb38d6792824a604d721fb6beedf9b5c93b54456
get web/fgf16 NikolaiVChr/f16 7c320fd69546998e0ac4077656fb5260d86e158b
get web/aero stanleybak/AeroBenchVVPython 94d44641d56c0881d789208fb8a9deb840a422e3
