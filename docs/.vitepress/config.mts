import { defineConfig, type DefaultTheme } from 'vitepress'
import { mkdir, writeFile } from 'node:fs/promises'
import { dirname, join } from 'node:path'
import legacyRoutes from './legacy-routes.json'

const repository = 'https://github.com/osrbot/microduck-ros2-isaac'

const search: DefaultTheme.Config['search'] = {
  provider: 'local',
  options: {
    detailedView: true,
    locales: {
      zh: {
        translations: {
          button: {
            buttonText: '搜索文档',
            buttonAriaLabel: '搜索文档'
          },
          modal: {
            displayDetails: '显示详细列表',
            resetButtonTitle: '清除查询',
            backButtonTitle: '关闭搜索',
            noResultsText: '没有找到相关结果',
            footer: {
              selectText: '选择',
              navigateText: '切换',
              closeText: '关闭'
            }
          }
        }
      }
    }
  }
}

const helpSidebar: DefaultTheme.SidebarItem[] = [
  {
    text: 'Help',
    items: [
      { text: 'Troubleshooting', link: '/microduck/troubleshooting' },
      { text: 'FAQ', link: '/microduck/faq' }
    ]
  }
]

const englishTutorialSidebar: DefaultTheme.SidebarItem[] = [
  {
    text: 'Start',
    items: [
      { text: '1. Pick a route', link: '/microduck/guide/' },
      { text: '2. Check your computer', link: '/microduck/guide/installation' }
    ]
  },
  {
    text: 'ROS 2',
    items: [
      { text: '3. Open MicroDuck in RViz', link: '/microduck/ros2/' },
      { text: '4. Move the camera and joints', link: '/microduck/ros2/rviz' },
      { text: '5. Try the ROS 2 examples', link: '/microduck/ros2/examples' }
    ]
  },
  {
    text: 'Isaac Sim',
    items: [
      { text: '6. Open MicroDuck in Isaac Sim', link: '/microduck/isaac/' },
      { text: '7. Make the duck walk', link: '/microduck/isaac/policy-playback' },
      { text: '8. Play with the moves', link: '/microduck/isaac/playground' }
    ]
  },
  {
    text: 'Control and training',
    items: [
      { text: '9. Connect ROS 2 and Isaac', link: '/microduck/ros2/isaac-control' },
      { text: '10. Train a walking policy', link: '/microduck/isaac/training' }
    ]
  },
  {
    text: 'Case study: continuous rolling',
    items: [
      { text: '11. Watch the result and start training', link: '/microduck/isaac/continuous-roll' },
      { text: '12. Parameters and rewards', link: '/microduck/isaac/roll-parameters' },
      { text: '13. Three rounds of debugging', link: '/microduck/isaac/roll-debugging' },
      { text: '14. Evaluate and export video', link: '/microduck/isaac/roll-validation' },
      { text: '15. Modify a training task', link: '/microduck/isaac/custom-environment' }
    ]
  },
  {
    text: 'Advanced: MuJoCo',
    items: [
      { text: '16. Recovery and turning', link: '/microduck/guide/velstand-v8' },
      { text: '17. Continue training a model', link: '/microduck/guide/training-checkpoints' },
      { text: '18. Pick up a block', link: '/microduck/guide/production' }
    ]
  }
]

const xgoduckSidebar: DefaultTheme.SidebarItem[] = [{
  text: 'XGO Duck',
  items: [
    { text: 'Overview and model scope', link: '/xgoduck/' },
    { text: 'CPU walking baseline', link: '/xgoduck/simulation' },
    { text: 'Behavior policies and demos', link: '/xgoduck/behaviors' },
    { text: 'Native RViz and rqt desktop', link: '/xgoduck/ros_learn/native-gui' },
    { text: 'ROS 2 lesson 1: observe over SSH', link: '/xgoduck/ros_learn/ros2-milestone1' },
    { text: 'ROS 2 lesson 2: command velocity', link: '/xgoduck/ros_learn/ros2-milestone2' },
    { text: 'ROS 2 lesson 3: odometry and TF', link: '/xgoduck/ros_learn/ros2-milestone3' },
    { text: 'ROS 2 lesson 4: robot model in RViz', link: '/xgoduck/ros_learn/ros2-milestone4' },
    { text: 'ROS 2 lesson 5: obstacles and LiDAR', link: '/xgoduck/ros_learn/ros2-milestone5' },
    { text: 'Physical robot: read-only ROS bridge', link: '/xgoduck/physical-bridge' },
    { text: 'Physical ToF: live grid and validity', link: '/xgoduck/tof-sensor' },
    { text: 'Physical connection and navigation', link: '/xgoduck/navigation' }
  ]
}]

const commonSidebar: DefaultTheme.SidebarItem[] = [{
  text: 'Workspace',
  items: [
    { text: 'Repository layout', link: '/common/repository-layout' },
    { text: 'Licensing', link: '/common/project/licensing' },
    { text: 'Contributing', link: '/common/project/contributing' }
  ]
}]

const englishTheme: DefaultTheme.Config = {
  siteTitle: 'MicroDuck & XGO Duck',
  externalLinkIcon: true,
  search,
  socialLinks: [{ icon: 'github', link: repository }],
  nav: [
    { text: 'Choose a robot', link: '/' },
    { text: 'MicroDuck', link: '/microduck/' },
    { text: 'XGO Duck', link: '/xgoduck/' },
    { text: 'Repository layout', link: '/common/repository-layout' },
    { text: 'Help', items: [
      { text: 'MicroDuck troubleshooting', link: '/microduck/troubleshooting' },
      { text: 'MicroDuck FAQ', link: '/microduck/faq' },
      { text: 'Licensing', link: '/common/project/licensing' }
    ] }
  ],
  sidebar: {
    '/microduck/': englishTutorialSidebar,
    '/xgoduck/': xgoduckSidebar,
    '/common/': commonSidebar,
    '/microduck/troubleshooting': helpSidebar,
    '/microduck/faq': helpSidebar,
    '/microduck/guide/': englishTutorialSidebar,
    '/microduck/ros2/': englishTutorialSidebar,
    '/microduck/isaac/': englishTutorialSidebar,
    '/microduck/concepts/': [
      {
        text: 'Concepts',
        items: [{ text: 'Architecture', link: '/microduck/concepts/architecture' }]
      }
    ],
    '/microduck/reference/': [
      {
        text: 'Contributor notes',
        items: [
          { text: 'Model and source versions', link: '/microduck/reference/upstream-alignment' },
          { text: 'Tested setup', link: '/microduck/reference/environment' },
          { text: 'How this project was tested', link: '/microduck/reference/validation' },
          { text: 'Saved test results', link: '/microduck/reference/results' },
          { text: 'Known limitations', link: '/microduck/reference/limitations' }
        ]
      }
    ],
    '/common/project/': [
      {
        text: 'Project',
        items: [
          { text: 'Licensing', link: '/common/project/licensing' },
          { text: 'Livestream guide', link: '/common/project/livestream' },
          { text: 'Contributing', link: '/common/project/contributing' }
        ]
      }
    ]
  },
  outline: { level: [2, 3], label: 'On this page' },
  docFooter: { prev: 'Previous', next: 'Next' },
  darkModeSwitchLabel: 'Appearance',
  sidebarMenuLabel: 'Menu',
  returnToTopLabel: 'Return to top',
  langMenuLabel: 'Change language',
  notFound: {
    title: 'Page not found',
    quote: 'The duck is here. This page waddled off.',
    linkLabel: 'Go to the documentation home',
    linkText: 'Back to home'
  },
  footer: {
    message: 'Open-source tutorial by OSRBOT × GPUS.',
    copyright: 'Original integration code is licensed under Apache-2.0.'
  }
}

const chineseHelpSidebar: DefaultTheme.SidebarItem[] = [
  {
    text: '帮助',
    items: [
      { text: '故障排查', link: '/zh/microduck/troubleshooting' },
      { text: '常见问题', link: '/zh/microduck/faq' }
    ]
  }
]

const chineseTutorialSidebar: DefaultTheme.SidebarItem[] = [
  {
    text: '准备环境',
    items: [
      { text: '1. 选择学习路线', link: '/zh/microduck/guide/' },
      { text: '2. 安装与环境检查', link: '/zh/microduck/guide/installation' }
    ]
  },
  {
    text: 'ROS 2',
    items: [
      { text: '3. 在 RViz 中显示模型', link: '/zh/microduck/ros2/' },
      { text: '4. 调整视角和关节', link: '/zh/microduck/ros2/rviz' },
      { text: '5. 运行动作和遥控例程', link: '/zh/microduck/ros2/examples' }
    ]
  },
  {
    text: 'Isaac Sim',
    items: [
      { text: '6. 打开 MicroDuck 模型', link: '/zh/microduck/isaac/' },
      { text: '7. 回放行走策略', link: '/zh/microduck/isaac/policy-playback' },
      { text: '8. 操作多动作游乐场', link: '/zh/microduck/isaac/playground' }
    ]
  },
  {
    text: '控制与训练',
    items: [
      { text: '9. 用 ROS 2 控制 Isaac', link: '/zh/microduck/ros2/isaac-control' },
      { text: '10. 训练行走策略', link: '/zh/microduck/isaac/training' }
    ]
  },
  {
    text: '实战：连续翻滚',
    items: [
      { text: '11. 训练连续翻滚', link: '/zh/microduck/isaac/continuous-roll' },
      { text: '12. 参数与奖励', link: '/zh/microduck/isaac/roll-parameters' },
      { text: '13. 三轮调参过程', link: '/zh/microduck/isaac/roll-debugging' },
      { text: '14. 评估模型并录制视频', link: '/zh/microduck/isaac/roll-validation' },
      { text: '15. 修改一个训练任务', link: '/zh/microduck/isaac/custom-environment' }
    ]
  },
  {
    text: '进阶：MuJoCo 训练',
    items: [
      { text: '16. 训练起身和转向', link: '/zh/microduck/guide/velstand-v8' },
      { text: '17. 用现成模型继续训练', link: '/zh/microduck/guide/training-checkpoints' },
      { text: '18. 用鸭嘴叼起方块', link: '/zh/microduck/guide/production' }
    ]
  }
]

const chineseTheme: DefaultTheme.Config = {
  siteTitle: 'MicroDuck & XGO Duck',
  externalLinkIcon: true,
  search,
  socialLinks: [{ icon: 'github', link: repository }],
  nav: [
    { text: '选择机器人', link: '/zh/' },
    { text: 'MicroDuck', link: '/zh/microduck/' },
    { text: 'XGO Duck（英文）', link: '/xgoduck/' },
    { text: '目录说明（英文）', link: '/common/repository-layout' },
    { text: '帮助', items: [
      { text: 'MicroDuck 故障排查', link: '/zh/microduck/troubleshooting' },
      { text: 'MicroDuck 常见问题', link: '/zh/microduck/faq' }
    ] }
  ],
  sidebar: {
    '/zh/microduck/troubleshooting': chineseHelpSidebar,
    '/zh/microduck/faq': chineseHelpSidebar,
    '/zh/microduck/guide/': chineseTutorialSidebar,
    '/zh/microduck/ros2/': chineseTutorialSidebar,
    '/zh/microduck/isaac/': chineseTutorialSidebar,
    '/zh/microduck/concepts/': [
      {
        text: '概念',
        items: [{ text: '项目架构', link: '/zh/microduck/concepts/architecture' }]
      }
    ],
    '/zh/microduck/reference/': [
      {
        text: '维护者资料',
        items: [
          { text: '模型与源码版本', link: '/zh/microduck/reference/upstream-alignment' },
          { text: '测试过的环境', link: '/zh/microduck/reference/environment' },
          { text: '这个项目怎么测试', link: '/zh/microduck/reference/validation' },
          { text: '保留的测试记录', link: '/zh/microduck/reference/results' },
          { text: '已知限制', link: '/zh/microduck/reference/limitations' }
        ]
      }
    ],
    '/zh/common/project/': [
      {
        text: '项目',
        items: [
          { text: '许可说明', link: '/zh/common/project/licensing' },
          { text: '直播演示指南', link: '/zh/common/project/livestream' },
          { text: '参与贡献', link: '/zh/common/project/contributing' }
        ]
      }
    ]
  },
  outline: { level: [2, 3], label: '本页内容' },
  docFooter: { prev: '上一页', next: '下一页' },
  darkModeSwitchLabel: '外观',
  sidebarMenuLabel: '目录',
  returnToTopLabel: '回到顶部',
  langMenuLabel: '切换语言',
  notFound: {
    title: '页面不存在',
    quote: '鸭子还在，这一页跑丢了。',
    linkLabel: '返回文档首页',
    linkText: '返回首页'
  },
  footer: {
    message: 'OSRBOT × GPUS 开源技术教程。',
    copyright: '原创兼容代码采用 Apache-2.0 许可。'
  }
}

export default defineConfig({
  title: 'MicroDuck & XGO Duck',
  description:
    'Robot-specific ROS 2, MuJoCo and Isaac workflows for MicroDuck and XGO Duck.',
  base: '/microduck-ros2-isaac/',
  cleanUrls: true,
  async buildEnd(site) {
    // Preserve old published bookmarks without duplicating source pages.
    for (const [previous, canonical] of Object.entries(legacyRoutes)) {
      const target = site.base + canonical.replace(/index$/, '')
      const output = join(site.outDir, previous + '.html')
      await mkdir(dirname(output), { recursive: true })
      await writeFile(output, `<!doctype html><meta charset="utf-8"><meta http-equiv="refresh" content="0;url=${target}"><link rel="canonical" href="${target}"><title>Page moved</title><p><a href="${target}">Continue to the relocated guide</a></p><script>location.replace(${JSON.stringify(target)}+location.search+location.hash)</script>`)
    }
  },
  appearance: true,
  lastUpdated: false,
  sitemap: {
    hostname: 'https://osrbot.github.io/microduck-ros2-isaac/'
  },
  head: [
    ['link', { rel: 'icon', type: 'image/svg+xml', href: '/microduck-ros2-isaac/favicon.svg' }],
    ['meta', { name: 'theme-color', content: '#faf8f2' }],
    ['meta', { name: 'author', content: 'OSRBOT community' }],
    ['meta', { property: 'og:type', content: 'website' }],
    ['meta', { property: 'og:site_name', content: 'MicroDuck & XGO Duck' }],
    ['meta', { property: 'og:title', content: 'MicroDuck & XGO Duck' }],
    ['meta', { property: 'og:url', content: 'https://osrbot.github.io/microduck-ros2-isaac/' }],
    [
      'meta',
      {
        property: 'og:image',
        content: 'https://osrbot.github.io/microduck-ros2-isaac/og.png'
      }
    ],
    [
      'meta',
      {
        property: 'og:description',
        content:
          'Open MicroDuck in RViz, move its joints, and run the walking policy in Isaac Sim.'
      }
    ],
    ['meta', { name: 'twitter:card', content: 'summary_large_image' }],
    ['meta', { name: 'twitter:title', content: 'MicroDuck & XGO Duck' }],
    [
      'meta',
      {
        name: 'twitter:description',
        content: 'A practical ROS 2 and Isaac Sim tutorial for MicroDuck.'
      }
    ],
    [
      'meta',
      {
        name: 'twitter:image',
        content: 'https://osrbot.github.io/microduck-ros2-isaac/og.png'
      }
    ]
  ],
  locales: {
    root: {
      label: 'English',
      lang: 'en-US',
      title: 'MicroDuck & XGO Duck',
      description:
        'Robot-specific ROS 2, MuJoCo and Isaac workflows for MicroDuck and XGO Duck.',
      themeConfig: englishTheme
    },
    zh: {
      label: '简体中文',
      lang: 'zh-CN',
      link: '/zh/',
      title: 'MicroDuck & XGO Duck',
      description: '按机器人区分的 ROS 2、MuJoCo 和 Isaac 教程。',
      themeConfig: chineseTheme
    }
  },
  themeConfig: englishTheme
})
