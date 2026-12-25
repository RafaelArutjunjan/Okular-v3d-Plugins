/*
    SPDX-FileCopyrightText: 2004-2008 Albert Astals Cid <aacid@kde.org>
    SPDX-FileCopyrightText: 2004 Enrico Ros <eros.kde@email.it>

    Work sponsored by the LiMux project of the city of Munich:
    SPDX-FileCopyrightText: 2017 Klarälvdalens Datakonsult AB a KDAB Group company <info@kdab.com>

    SPDX-License-Identifier: GPL-2.0-or-later
*/

#ifndef _OKULAR_GENERATOR_PDF_H_
#define _OKULAR_GENERATOR_PDF_H_

// #include "synctex/synctex_parser.h"

#include <poppler-qt6.h>
#include <poppler-version.h>

#define POPPLER_VERSION_MACRO ((POPPLER_VERSION_MAJOR << 16) | (POPPLER_VERSION_MINOR << 8) | (POPPLER_VERSION_MICRO))

#include <QBitArray>
#include <QPointer>

#include <core/annotations.h>
#include <core/document.h>
#include <core/generator.h>
#include <core/printoptionswidget.h>
#include <interfaces/configinterface.h>
#include <interfaces/printinterface.h>
#include <interfaces/saveinterface.h>

#include <unordered_map>

// ========== begin v3d ==========
#include <QCache>
#include <QHash>
#include <QMutex>
#include <QThreadPool>
#include <atomic>
#include <set>
#include <tuple>
#include "Prc/Pdf3dView.h"
#include "V3dModelManager.h"
// ========== end v3d ==========

class PDFOptionsPage;
class PopplerAnnotationProxy;

/**
 * @short A generator that builds contents from a PDF document.
 *
 * All Generator features are supported and implemented by this one.
 * Internally this holds a reference to xpdf's core objects and provides
 * contents generation using the PDFDoc object and a couple of OutputDevices
 * called Okular::OutputDev and Okular::TextDev (both defined in gp_outputdev.h).
 *
 * For generating page contents we tell PDFDoc to render a page and grab
 * contents from out OutputDevs when rendering finishes.
 *
 */
class PDFGenerator : public Okular::Generator, public Okular::ConfigInterface, public Okular::PrintInterface, public Okular::SaveInterface
{
    Q_OBJECT
    Q_INTERFACES(Okular::Generator)
    Q_INTERFACES(Okular::ConfigInterface)
    Q_INTERFACES(Okular::PrintInterface)
    Q_INTERFACES(Okular::SaveInterface)

// ========== begin v3d ==========
public:
    V3dModelManager modelManager{ document() };

    // Key for the PDF page background cache (m_BackgroundCache). stateSig
    // identifies which of the page's push-button widgets are visible (the
    // frames of an animate-package animation); generation is bumped by
    // anything else that changes what poppler draws (layers, settings).
    struct BackgroundKey {
        int page = -1;
        int width = 0;
        int height = 0;
        int rotation = 0;
        quint64 stateSig = 0;
        int generation = 0;
        QRect tile; // the part of the page when zoomed in, else null
        bool operator==(const BackgroundKey &o) const {
            return page == o.page && width == o.width && height == o.height && rotation == o.rotation && stateSig == o.stateSig && generation == o.generation && tile == o.tile;
        }
    };
// ========== end v3d ==========

public:
    PDFGenerator(QObject *parent, const QVariantList &args);
    ~PDFGenerator() override;

    // [INHERITED] load a document and fill up the pagesVector
    Okular::Document::OpenResult loadDocumentWithPassword(const QString &filePath, QList<Okular::Page *> &pagesVector, const QString &password) override;
    Okular::Document::OpenResult loadDocumentFromDataWithPassword(const QByteArray &fileData, QList<Okular::Page *> &pagesVector, const QString &password) override;
    void loadPages(QList<Okular::Page *> &pagesVector, int rotation = -1, bool clear = false);
    // [INHERITED] document information
    Okular::DocumentInfo generateDocumentInfo(const QSet<Okular::DocumentInfo::Key> &keys) const override;
    const Okular::DocumentSynopsis *generateDocumentSynopsis() override;
    Okular::FontInfo::List fontsForPage(int page) override;
    const QList<Okular::EmbeddedFile *> *embeddedFiles() const override;
    PageLayout defaultPageLayout() const override;
    bool defaultPageContinuous() const override;
    PageSizeMetric pagesSizeMetric() const override
    {
        return Pixels;
    }
    QAbstractItemModel *layersModel() const override;
    Okular::BackendOpaqueAction::OpaqueActionResult opaqueAction(const Okular::BackendOpaqueAction *action) override;

    // [INHERITED] document information
    bool isAllowed(Okular::Permission permission) const override;

    // [INHERITED] perform actions on document / pages
    QImage image(Okular::PixmapRequest *request) override;

    // [INHERITED] print page using an already configured kprinter
    Okular::Document::PrintError print(QPrinter &printer) override;

    // [INHERITED] reply to some metadata requests
    QVariant metaData(const QString &key, const QVariant &option) const override;

    // [INHERITED] reparse configuration
    bool reparseConfig() override;
    void addPages(KConfigDialog *) override;

    // [INHERITED] text exporting
    Okular::ExportFormat::List exportFormats() const override;
    bool exportTo(const QString &fileName, const Okular::ExportFormat &format) override;

    // [INHERITED] print interface
    Okular::PrintOptionsWidget *printConfigurationWidget() const override;

    // [INHERITED] save interface
    bool supportsOption(SaveOption) const override;
    bool save(const QString &fileName, SaveOptions options, QString *errorText) override;
    Okular::AnnotationProxy *annotationProxy() const override;

    bool canSign() const override;
    std::pair<Okular::SigningResult, QString> sign(const Okular::NewSignatureData &oData, const QString &rFilename) override;

    Okular::CertificateStore *certificateStore() const override;

    QByteArray requestFontData(const Okular::FontInfo &font) override;

    static void okularToPoppler(const Okular::NewSignatureData &oData, Poppler::PDFConverter::NewSignatureData *pData);

    enum DocumentAdditionalActionType {
        CloseDocument,
        SaveDocumentStart,
        SaveDocumentFinish,
        PrintDocumentStart,
        PrintDocumentFinish,
    };
    Okular::Action *additionalDocumentAction(Okular::Document::DocumentAdditionalActionType type) override;

protected:
    SwapBackingFileResult swapBackingFile(QString const &newFileName, QList<Okular::Page *> &newPagesVector) override;
    bool doCloseDocument() override;
    Okular::TextPage *textPage(Okular::TextRequest *request) override;

private:
    Okular::Document::OpenResult init(QList<Okular::Page *> &pagesVector, const QString &password);

    // create the document synopsis hierarchy
    void addSynopsisChildren(const QList<Poppler::OutlineItem> &outlineItems, QDomNode *parentDestination);
    // fetch annotations from the pdf file and add they to the page
    void addAnnotations(Poppler::Page *popplerPage, Okular::Page *page);
    // fetch the transition information and add it to the page
    void addTransition(Poppler::Page *pdfPage, Okular::Page *page);
    // fetch the poppler page form fields
    QList<Okular::FormField *> getFormFields(Poppler::Page *popplerPage);

    Okular::TextPage *abstractTextPage(const std::vector<std::unique_ptr<Poppler::TextBox>> &text, double height, double width, int rot);

    void resolveMediaLinkReferences(Okular::Page *page);
    void resolveMediaLinkReference(Okular::Action *action);

    bool setDocumentRenderHints();

    // poppler dependent stuff
    std::unique_ptr<Poppler::Document> pdfdoc;

    void xrefReconstructionHandler();

    // misc variables for document info and synopsis caching
    QString documentFilePath;
    bool docSynopsisDirty;
    bool xrefReconstructed;
    bool hasVisibleOverprint;
    Okular::DocumentSynopsis docSyn;
    mutable bool docEmbeddedFilesDirty;
    mutable QList<Okular::EmbeddedFile *> docEmbeddedFiles;
    int nextFontPage;
    PopplerAnnotationProxy *annotProxy;
    mutable Okular::CertificateStore *certStore;
    // the hash below only contains annotations that were present on the file at open time
    // this is enough for what we use it for
    QHash<Okular::Annotation *, Poppler::Annotation *> annotationsOnOpenHash;

    QBitArray rectsGenerated;

    QPointer<PDFOptionsPage> pdfOptionsPage;

    bool documentHasPassword = false;
    QHash<int, Okular::Action *> m_additionalDocumentActions;
    void setAdditionalDocumentAction(Okular::Document::DocumentAdditionalActionType type, Okular::Action *action);

// ========== begin v3d ==========
    // Add the v3d models embedded as rich-media file attachments on `page`
    // (exception boundary into the v3d parsing stack, see addAnnotations()).
    void addV3dModelsFromAnnotation(Poppler::Annotation *annotation, Okular::Page *page);
    // The initial view of the annotation with this unique name in the current
    // document, or nullptr if it is unknown. Only needed for PRC models.
    const Pdf3dView *view3d(const QString &annotationName);
    std::optional<std::vector<Pdf3dAnnotation>> m_3dViews;
    // Only set while a document is loaded from memory
    QByteArray m_DocumentData;
    // Render the page's v3d models onto `img` and update the v3d caches
    // (exception boundary into the v3d rendering stack, see image()).
    void renderV3dModels(QImage &img, Okular::PixmapRequest *request);

    // Last fully rendered page image (any page/size), used to serve stale
    // PageView-priority requests during an active presentation-only refresh
    // (see image()).
    struct LastPageImage {
        int page = -1;
        QSize size;
        QImage image;
    };
    LastPageImage m_LastPageImage;

    // Static PDF page background (poppler output before the v3d paste)
    // per (page, size, rotation). Dragging a v3d model causes the entire
    // page pixmap to be re-requested on every frame, but only the v3d
    // sub-image changes: image() reuses the cached background instead of
    // re-running poppler (~40 ms per frame at presentation size) and
    // composites the latest model image on top of it.

    // Byte-limited LRU (cost in KiB). Besides v3d pages it also holds the
    // rendered states of pages whose only form fields are push buttons
    // switched by JavaScript (animate-package frames): without it every
    // frame change re-runs poppler on the whole page, which at 4K is far
    // slower than the animation's frame interval, even on later loops.
    static constexpr int BackgroundCacheMaxKiB = 6 * 1024 * 1024; // 6 GiB in KiB (QCache cost is an int)
    QCache<BackgroundKey, QImage> m_BackgroundCache{ BackgroundCacheMaxKiB };

    // When zoomed in, only the last background is kept: that is enough for
    // rotating a model, while every scroll position has a different one.
    struct TileBackground {
        BackgroundKey key;
        QImage image;
    };
    TileBackground m_TileBackground;
    std::atomic<int> m_CacheGeneration{ 0 };

    // Cache key for `request`, and whether the page's background may be
    // cached at all (v3d models, or frame-switching push-button widgets).
    BackgroundKey backgroundKeyFor(const Okular::PixmapRequest *request, bool &cacheable);

    // m_BackgroundCache is also filled by the pre-render workers below, so
    // every access goes through these helpers (m_CacheMutex is always taken
    // after, never before, userMutex()).
    QMutex m_CacheMutex;
    QImage cacheLookup(const BackgroundKey &key);
    // The largest cached background of the whole page, scaled to the size in `key`.
    QImage cacheLookupScaled(const BackgroundKey &key);
    void cacheStore(const BackgroundKey &key, const QImage &image);
    static quint64 visibilitySignature(const QList<bool> &visible);

    // Pre-rendering of animation frames: when a frame-switching page is first
    // requested at some size (this includes Okular's preload request for the
    // next slide), all of its frame states are rendered in the background
    // with private poppler document instances, so the animation never has to
    // render a frame while playing. Disabled for password protected files
    // and documents not loaded from a path.
    QThreadPool m_PrewarmPool;
    std::set<std::tuple<int, int, int, int, int>> m_PrewarmScheduled;
    std::atomic<bool> m_PrewarmCancel{ false };
    void schedulePrewarm(const Okular::PixmapRequest *request, double dpiX, double dpiY);
// ========== end v3d ==========
};

// ========== begin v3d ==========
inline size_t qHash(const PDFGenerator::BackgroundKey &key, size_t seed = 0)
{
    size_t h = qHash(key.page, seed);
    h = qHash(key.width, h);
    h = qHash(key.height, h);
    h = qHash(key.rotation, h);
    h = qHash(key.stateSig, h);
    h = qHash(key.generation, h);
    return h;
}
// ========== end v3d ==========

#endif

/* kate: replace-tabs on; indent-width 4; */
