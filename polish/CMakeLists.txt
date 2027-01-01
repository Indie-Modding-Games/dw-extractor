# The tests run in this repository's CI, not in every build of the engine.
if(NOT DWE_EXTRACTOR_TESTS)
    set(BUILD_TESTING OFF)
endif()

dwe_add_module(polish
    LAYER systems
    SOURCES
        src/DrawnClips.cpp
        src/PolishChoices.cpp
        src/PolishedClips.cpp
        src/PolishPack.cpp
        src/pass/Body.cpp
        src/pass/BodyParts.cpp
        src/pass/BodyShape.cpp
        src/pass/ClipLibrary.cpp
        src/pass/Curve.cpp
        src/pass/DrawnKeys.cpp
        src/pass/FeetStep.cpp
        src/pass/Figure.cpp
        src/pass/FigureParts.cpp
        src/pass/FloorStep.cpp
        src/pass/GestureMoves.cpp
        src/pass/GestureStep.cpp
        src/pass/HitStep.cpp
        src/pass/HomeStep.cpp
        src/pass/IdleSteps.cpp
        src/pass/LimbReach.cpp
        src/pass/MeetStep.cpp
        src/pass/PolishMath.cpp
        src/pass/PolishPass.cpp
        src/pass/RestStep.cpp
        src/pass/Rig.cpp
        src/pass/SmoothClips.cpp
        src/pass/SwingStep.cpp
        src/pass/TrackMeasures.cpp
    DEPS core assets)

# The first start waits for every species, some 170 of them: debug builds optimise the pass too.
target_compile_options(dwe_polish PRIVATE "$<$<AND:$<CONFIG:Debug>,$<NOT:$<BOOL:${WIN32}>>>:-O2>")

if(BUILD_TESTING)
    # The made-up model of the tests is built with the fixture of the assets tests.
    target_include_directories(dwe_polish_tests PRIVATE
        ${PROJECT_SOURCE_DIR}/packages/engine/assets/tests)
endif()
