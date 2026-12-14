project('swerve_estimator', ['cpp'],
        default_options: ['warning_level=1', 'cpp_std=c++23',
                          'b_colorout=auto', 'optimization=2', 'b_pie=true'])

subdir('semiwrap')

swerve_estimator_sources += files(
  'frc_factor_graph/src/swerve_estimator.cpp',
  'frc_factor_graph/src/main.cpp',
)

cpp = meson.get_compiler('cpp')
libs_path = meson.current_source_dir() + '/gtsam/lib'

swerve_estimator_deps += [
  cpp.find_library('libgtsamRelWithDebInfo', dirs: libs_path, static: true, required: true),
  cpp.find_library('libmetis-gtsamRelWithDebInfo', dirs: libs_path, static: true, required: true),
  cpp.find_library('libcephes-gtsamRelWithDebInfo', dirs: libs_path, static: true, required: true),
  declare_dependency(include_directories: [
    'frc_factor_graph/include',
    'gtsam/include',
    ])
]

subdir('semiwrap/modules')
