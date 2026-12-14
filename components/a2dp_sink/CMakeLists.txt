idf_component_register(SRCS "a2dp_sink.c" INCLUDE_DIRS "include"
                       REQUIRES bt jbt_proto audio_out esp_timer esp_audio_codec)
