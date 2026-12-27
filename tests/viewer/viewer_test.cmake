# Goruntuleyiciyi calistirir ve cikis kodunu tam olarak denetler, WILL_FAIL her hata kodunu kabul ederdi.
# cmake -DVIEWER=<exe> -DOUTPUT=<klasor> -DCASE=draw|bad_arguments [-DAPI=dx12|vulkan] -P viewer_test.cmake
cmake_minimum_required(VERSION 3.28)

function(require_exit expected result what)
    if(NOT result STREQUAL expected)
        message(FATAL_ERROR "${what}: expected exit code ${expected}, got ${result}")
    endif()
endfunction()

function(run_viewer expected)
    execute_process(COMMAND "${VIEWER}" ${ARGN} RESULT_VARIABLE result)
    list(JOIN ARGN " " arguments)
    require_exit("${expected}" "${result}" "wimble_viewer ${arguments}")
endfunction()

file(MAKE_DIRECTORY "${OUTPUT}")

if(CASE STREQUAL "draw")
    set(scene --api ${API} --scene crowd --agents 2000 --width 640 --height 360 --headless)
    # Onceki calistirmanin dosyalari bu calistirmanin sonucu sanilmasin.
    file(REMOVE "${OUTPUT}/first.png" "${OUTPUT}/first.json" "${OUTPUT}/second.png" "${OUTPUT}/second.json"
        "${OUTPUT}/kept.json")
    foreach(turn IN ITEMS first second)
        run_viewer(0 ${scene} --frames 70 --capture "${OUTPUT}/${turn}.png" --stats "${OUTPUT}/${turn}.json")
        file(READ "${OUTPUT}/${turn}.json" stats)
        # Ilk 60 kare yazilmaz.
        foreach(series IN ITEMS frame_ns gpu_ns)
            string(JSON count LENGTH "${stats}" ${series})
            if(NOT count EQUAL 10)
                message(FATAL_ERROR "${turn}.json has ${count} values in ${series}, expected 10")
            endif()
        endforeach()
    endforeach()
    execute_process(COMMAND "${CMAKE_COMMAND}" -E compare_files "${OUTPUT}/first.png" "${OUTPUT}/second.png"
        RESULT_VARIABLE result)
    require_exit(0 "${result}" "the same command drew two different images")

    # Goruntu yazilamasa da olcum kalir.
    run_viewer(1 ${scene} --frames 1 --capture "${OUTPUT}/missing/image.png" --stats "${OUTPUT}/kept.json")
    if(NOT EXISTS "${OUTPUT}/kept.json")
        message(FATAL_ERROR "the statistics were lost with the image")
    endif()
elseif(CASE STREQUAL "bad_arguments")
    set(scene --api dx12 --scene triangle --headless --frames 1)
    run_viewer(2)
    run_viewer(2 ${scene} --unknown 1)
    run_viewer(2 ${scene} --stats)
    run_viewer(2 ${scene} --width 12x)
    run_viewer(2 ${scene} --width +12)
    # 32 bitte basa sarinca 1 olur.
    run_viewer(2 ${scene} --agents -4294967295)
    run_viewer(2 ${scene} --capture --headless)
    run_viewer(2 ${scene} --stats --headless)
    run_viewer(2 ${scene} --width 16384 --height 16384 --capture "${OUTPUT}/large.png")
    # Bos deger fonksiyonun listesinde kaybolurdu.
    foreach(option IN ITEMS --capture --stats)
        execute_process(COMMAND "${VIEWER}" ${scene} ${option} "" RESULT_VARIABLE result)
        require_exit(2 "${result}" "wimble_viewer with an empty ${option}")
    endforeach()
else()
    message(FATAL_ERROR "unknown CASE '${CASE}'")
endif()
